// The navigation grid engine in the server: map and model loading with the checks, the terrain heights through
// GridMap, and the per-thread decode caches and searchers.

#include "NavGridManager.h"

#include "GridDefines.h"
#include "GridMap.h"
#include "Log.h"
#include "Timer.h"

#include <sys/stat.h>

namespace
{
// one thread's decode cache, its views of the grids it searched and its searcher
struct ThreadNav
{
    std::unique_ptr<NavGrid::BlockCache> cache;
    std::unordered_map<uint32, std::unique_ptr<NavGrid::View>> views;  // by the grid's uid
    NavGrid::Searcher searcher;
};
thread_local std::unique_ptr<ThreadNav> t_nav;

bool FileExists(std::string const& path)
{
    struct stat st;
    return stat(path.c_str(), &st) == 0;
}
}

NavGridTerrain::NavGridTerrain() = default;
NavGridTerrain::~NavGridTerrain() = default;

bool NavGridTerrain::Load(NavGrid::MapData const& map, std::string const& mapsPath, std::string& error)
{
    for (int tx = 0; tx < 64; ++tx)
    {
        for (int tz = 0; tz < 64; ++tz)
        {
            NavGrid::TileB const* tile = map.tileAt(tx, tz);
            if (!tile || !tile->h.mapCrc)
                continue;

            // the tile's .map file: the grid of world x from the tile's z, of world y from its x
            int const gx = 63 - tz, gy = 63 - tx;
            char name[32];
            snprintf(name, sizeof(name), "%03u%02u%02u.map", uint32(map.map), uint32(gx), uint32(gy));
            std::string const path = mapsPath + name;
            uint32 crc = 0;
            if (!NavGrid::fileCrc32(path, crc))
            {
                error = path + " is missing";
                return false;
            }
            if (crc != tile->h.mapCrc)
            {
                error = path + " is not the file the navigation grid was built from (crc32 differs)";
                return false;
            }
            std::unique_ptr<GridMap> grid(new GridMap());
            if (!grid->loadData(path.c_str()))
            {
                error = "cannot load " + path;
                return false;
            }
            m_grids[gx][gy] = std::move(grid);
        }
    }
    return true;
}

bool NavGridTerrain::height(float x, float y, float& h) const
{
    int const gx = int(CENTER_GRID_ID - x / SIZE_OF_GRIDS), gy = int(CENTER_GRID_ID - y / SIZE_OF_GRIDS);
    if (gx < 0 || gy < 0 || gx >= MAX_NUMBER_OF_GRIDS || gy >= MAX_NUMBER_OF_GRIDS || !m_grids[gx][gy])
        return false;
    h = m_grids[gx][gy]->getHeight(x, y);
    return true;
}

NavGridManager& NavGridManager::Instance()
{
    static NavGridManager instance;
    return instance;
}

void NavGridManager::Configure(NavGridSettings const& settings)
{
    m_settings = settings;
    Reconfigure(settings);
    if (m_settings.enabled && m_settings.cacheMode == 1)
        m_shared.reset(new NavGrid::SharedCache(m_settings.cacheBlocks));
}

void NavGridManager::Reconfigure(NavGridSettings const& settings)
{
    m_creatureLimit.store(settings.creatureLimit, std::memory_order_relaxed);
    m_wanderStepLimit.store(settings.wanderStepLimit, std::memory_order_relaxed);
    m_creatureWork.store(settings.creatureWork, std::memory_order_relaxed);
    m_playerWork.store(settings.playerWork, std::memory_order_relaxed);
    m_queryMemo.store(std::min<uint32>(settings.queryMemo, 4096), std::memory_order_relaxed);
    m_playerLimit.store(settings.playerLimit, std::memory_order_relaxed);
    m_queryLogUs.store(settings.queryLogUs, std::memory_order_relaxed);
    m_queryLogIncomplete.store(settings.queryLogIncomplete, std::memory_order_relaxed);
    bool const logOn = settings.queryLogUs || settings.queryLogIncomplete;
    {
        std::lock_guard<std::mutex> lock(m_logLock);
        if (logOn && !m_log)
            m_log = fopen((settings.logsDir + "navquery.log").c_str(), "a");
        m_queryLogOn.store(logOn && m_log, std::memory_order_relaxed);
    }
}

void NavGridManager::LogQuery(char const* line)
{
    std::lock_guard<std::mutex> lock(m_logLock);
    if (!m_log)
        return;
    fputs(line, m_log);
    uint32 const now = WorldTimer::getMSTime();
    if (WorldTimer::getMSTimeDiff(m_logFlushed, now) >= 1000)
    {
        fflush(m_log);
        m_logFlushed = now;
    }
}

NavGrid::MapData const* NavGridManager::Load(uint32 id, bool model)
{
    std::lock_guard<std::mutex> lock(m_loadLock);
    auto& table = model ? m_models : m_maps;
    auto const known = table.find(id);
    if (known != table.end())
        return known->second.data.get();

    Entry& entry = table[id];
    char name[16];
    snprintf(name, sizeof(name), model ? "go%05u" : "%03u", id);
    std::string const dir = m_settings.gridPath.substr(0, m_settings.gridPath.find_last_not_of('/') + 1);
    if (!FileExists(dir + "/" + name + ".ngm"))
    {
        DETAIL_LOG("NavGrid: no navigation grid %s.ngm", name);
        return nullptr;
    }

    uint32 const start = WorldTimer::getMSTime();
    std::unique_ptr<NavGrid::MapData> data(new NavGrid::MapData());
    data->uid = m_nextUid++;
    std::string error;
    int const tiles = data->loadIndex(dir, name, true, m_settings.verifyTiles, &error);
    if (tiles < 0)
    {
        sLog.outError("NavGrid: the navigation grid %s is not used: %s", name, error.c_str());
        return nullptr;
    }
    std::unique_ptr<NavGridTerrain> terrain;
    if (!model)
    {
        terrain.reset(new NavGridTerrain());
        if (!terrain->Load(*data, m_settings.mapsPath, error))
        {
            sLog.outError("NavGrid: the navigation grid %s is not used: %s", name, error.c_str());
            return nullptr;
        }
        data->terr = terrain.get();
    }
    sLog.outString("NavGrid: loaded %s: %d tiles, %.1f MB, %u ms%s", name, tiles, data->bytes() / 1048576.0,
        WorldTimer::getMSTimeDiff(start, WorldTimer::getMSTime()), m_settings.verifyTiles ? " (checked)" : "");
    entry.data = std::move(data);
    entry.terrain = std::move(terrain);
    return entry.data.get();
}

NavGrid::MapData const* NavGridManager::GetMap(uint32 mapId)
{
    if (!m_settings.enabled)
        return nullptr;
    if (mapId < m_fast.size())
    {
        if (m_tried[mapId].load(std::memory_order_acquire))
            return m_fast[mapId].load(std::memory_order_acquire);
        NavGrid::MapData const* data = Load(mapId, false);
        m_fast[mapId].store(data, std::memory_order_release);
        m_tried[mapId].store(true, std::memory_order_release);
        return data;
    }
    return Load(mapId, false);
}

bool NavGridManager::LoadModel(uint32 displayId)
{
    if (!m_settings.enabled)
        return false;
    NavGrid::MapData const* data = Load(displayId, true);
    return data != nullptr;
}

NavGrid::MapData const* NavGridManager::GetModel(uint32 displayId)
{
    if (!m_settings.enabled)
        return nullptr;
    std::lock_guard<std::mutex> lock(m_loadLock);
    auto const it = m_models.find(displayId);
    return it == m_models.end() ? nullptr : it->second.data.get();
}

NavGrid::BlockCache& NavGridManager::GetCache()
{
    if (!t_nav)
    {
        t_nav.reset(new ThreadNav());
        if (m_shared)
            t_nav->cache.reset(new NavGrid::SharedCacheClient(*m_shared));
        else
            t_nav->cache.reset(new NavGrid::LocalCache(m_settings.cacheBlocks));
    }
    return *t_nav->cache;
}

NavGrid::Searcher& NavGridManager::GetSearcher(NavGrid::MapData const& grid)
{
    NavGrid::BlockCache& cache = GetCache();
    std::unique_ptr<NavGrid::View>& view = t_nav->views[grid.uid];
    if (!view)
        view.reset(new NavGrid::View(grid, cache));
    NavGrid::Searcher& searcher = t_nav->searcher;
    searcher.resetOptions();
    // the cell search after a construction error stays bounded (it never ran on the measured sets)
    searcher.cellLimit = 20000;
    searcher.bind(*view);
    return searcher;
}

void NavGridManager::Record(NavGrid::Searcher const& search, bool capped, uint64 nanoseconds, long decodes, long lookups)
{
    ++m_stats.queries;
    if (search.st.memo)
    {
        // a stored result: no search ran
        ++m_stats.memoHits;
        m_stats.nanoseconds += nanoseconds;
        return;
    }
    if (search.kind != NavGrid::PK_NORMAL)
        ++m_stats.incomplete;
    if (search.st.unreachable)
        ++m_stats.unreachable;
    if (search.st.nearFound && !search.st.nearRejected)
        ++m_stats.nearSpot;
    if (search.st.nearRejected)
        ++m_stats.nearRejected;
    if (capped && search.st.coarseLimit)
        ++m_stats.capped;
    if (search.st.repairs)
        ++m_stats.repairs;
    if (search.st.localRepairs)
        m_stats.localRepairs += uint64(search.st.localRepairs);
    if (search.st.workLimited || search.st.workCut)
        ++m_stats.workLimited;
    m_stats.work += uint64(search.st.work);
    m_stats.decodes += uint64(decodes);
    m_stats.lookups += uint64(lookups);
    m_stats.nanoseconds += nanoseconds;
    uint64 slowest = m_stats.slowest.load(std::memory_order_relaxed);
    while (nanoseconds > slowest && !m_stats.slowest.compare_exchange_weak(slowest, nanoseconds))
    {
    }
}

uint32 NavGridManager::GetLoadedMapsCount() const
{
    std::lock_guard<std::mutex> lock(m_loadLock);
    uint32 count = 0;
    for (auto const& entry : m_maps)
        if (entry.second.data)
            ++count;
    return count;
}

size_t NavGridManager::GetLoadedBytes() const
{
    std::lock_guard<std::mutex> lock(m_loadLock);
    size_t bytes = 0;
    for (auto const* table : { &m_maps, &m_models })
        for (auto const& entry : *table)
            if (entry.second.data)
                bytes += entry.second.data->bytes();
    return bytes;
}
