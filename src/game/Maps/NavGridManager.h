// The navigation grid engine in the server (Navigation.Engine 1): loads the grids of maps and transport models, checks
// them against their map index and the server's .map files, and gives every thread its decode cache and searcher.

#ifndef MANGOS_NAVGRID_MANAGER_H
#define MANGOS_NAVGRID_MANAGER_H

#include "Platform/Define.h"
#include "NavGrid/NavGridSearch.h"

#include <array>
#include <atomic>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

class GridMap;

// The settings of the navigation grid engine (Navigation.* in mangosd.conf).
struct NavGridSettings
{
    bool enabled = false;          // Navigation.Engine 1 and mmap.enabled
    uint32 cacheMode = 1;          // 0: one decode cache per thread, 1: one shared by all threads
    uint32 cacheBlocks = 32768;    // decoded blocks per thread, or in the shared cache
    uint32 creatureLimit = 0;      // coarse nodes of a search for a creature (0: no cap)
    float wanderStepLimit = 0.0f;  // the wander step rule's largest rise onto a model, yd (0: off)
    uint32 creatureWork = 0;       // the work limit of a creature's query (pets included) and of a walk query (0: none)
    uint32 playerWork = 0;         // the work limit of a player's or bot's query (0: none)
    uint32 queryMemo = 0;          // the memo of recent queries per thread, slots (0: none)
    uint32 playerLimit = 0;        // coarse nodes of a player's or bot's search, then a partial path (0: no limit)
    uint32 queryLogUs = 0;         // queries of at least this many microseconds go to navquery.log (0: none)
    bool queryLogIncomplete = false;  // every player or bot query that does not reach its end goes there too
    std::string logsDir;           // the folder of navquery.log
    bool verifyTiles = true;       // check every tile's crc32 and the links across tile edges when a map loads
    std::string gridPath;          // the data folder's navgrid/
    std::string mapsPath;          // the data folder's maps/
};

// The terrain heights a map's tiles derive from: the server's own .map files through GridMap, one per tile the map
// index lists with a .map crc, each checked against that crc.
class NavGridTerrain : public NavGrid::TerrainSource
{
    public:
        NavGridTerrain();
        ~NavGridTerrain() override;
        bool Load(NavGrid::MapData const& map, std::string const& mapsPath, std::string& error);
        bool height(float x, float y, float& h) const override;

    private:
        std::unique_ptr<GridMap> m_grids[64][64];
};

// What the navigation grid's searches did since startup (all threads).
struct NavGridStats
{
    std::atomic<uint64> queries{ 0 };       // path searches
    std::atomic<uint64> incomplete{ 0 };    // of them not complete (incomplete or no path)
    std::atomic<uint64> unreachable{ 0 };   // with an end the start cannot reach
    std::atomic<uint64> nearSpot{ 0 };      // ended at the nearest reachable spot beyond FindWalkPoly's box
    std::atomic<uint64> nearRejected{ 0 };  // whose nearest reachable spot needed too long a detour
    std::atomic<uint64> capped{ 0 };        // creature searches stopped by Navigation.CreatureSearchLimit
    std::atomic<uint64> repairs{ 0 };       // construction errors (the cell search after a funnel that failed)
    std::atomic<uint64> localRepairs{ 0 };  // funnel segments a restricted filter stopped, repaired by a local cell search
    std::atomic<uint64> workLimited{ 0 };   // queries the work limit stopped
    std::atomic<uint64> memoHits{ 0 };      // queries answered by the memo of recent queries
    std::atomic<uint64> work{ 0 };          // work units of all queries
    std::atomic<uint64> decodes{ 0 };       // blocks decoded
    std::atomic<uint64> lookups{ 0 };       // blocks looked up in the decode cache (the hits are lookups - decodes)
    std::atomic<uint64> nanoseconds{ 0 };   // time in the searches
    std::atomic<uint64> slowest{ 0 };       // the slowest search, ns
};

// Loads the navigation grid of each map and transport model once and shares it with every thread and instance; gives
// each thread its decode cache and its searcher.
class NavGridManager
{
    public:
        static NavGridManager& Instance();

        void Configure(NavGridSettings const& settings);
        // the settings a reload may change: the creature cap, the wander step rule, the work limits and the query log
        void Reconfigure(NavGridSettings const& settings);
        NavGridSettings const& Settings() const { return m_settings; }
        uint32 CreatureLimit() const { return m_creatureLimit.load(std::memory_order_relaxed); }
        float WanderStepLimit() const { return m_wanderStepLimit.load(std::memory_order_relaxed); }
        uint32 CreatureWorkLimit() const { return m_creatureWork.load(std::memory_order_relaxed); }
        uint32 PlayerWorkLimit() const { return m_playerWork.load(std::memory_order_relaxed); }
        uint32 QueryMemoSize() const { return m_queryMemo.load(std::memory_order_relaxed); }
        uint32 PlayerSearchLimit() const { return m_playerLimit.load(std::memory_order_relaxed); }
        // the query log (navquery.log): the threshold in microseconds (0: off unless incomplete player queries are logged)
        uint32 QueryLogUs() const { return m_queryLogUs.load(std::memory_order_relaxed); }
        bool QueryLogIncomplete() const { return m_queryLogIncomplete.load(std::memory_order_relaxed); }
        bool QueryLogOn() const { return m_queryLogOn.load(std::memory_order_relaxed); }
        void LogQuery(char const* line);
        bool IsActive() const { return m_settings.enabled; }

        // the map's grid, loaded on first use; null when it has none or it failed to load
        NavGrid::MapData const* GetMap(uint32 mapId);
        // a transport or elevator model's grid (goDDDDD), by display id
        bool LoadModel(uint32 displayId);
        NavGrid::MapData const* GetModel(uint32 displayId);

        // the calling thread's searcher with its options reset, bound to its view of the grid
        NavGrid::Searcher& GetSearcher(NavGrid::MapData const& grid);
        // the calling thread's decode cache
        NavGrid::BlockCache& GetCache();

        uint32 GetLoadedMapsCount() const;
        size_t GetLoadedBytes() const;

        // counts a finished path search: its time, the blocks it decoded and the blocks it looked up
        void Record(NavGrid::Searcher const& search, bool capped, uint64 nanoseconds, long decodes, long lookups);
        NavGridStats const& GetStats() const { return m_stats; }

    private:
        struct Entry
        {
            std::unique_ptr<NavGrid::MapData> data;
            std::unique_ptr<NavGridTerrain> terrain;
        };
        NavGrid::MapData const* Load(uint32 id, bool model);

        NavGridSettings m_settings;
        std::atomic<uint32> m_creatureLimit{ 0 };
        std::atomic<float> m_wanderStepLimit{ 0.0f };
        std::atomic<uint32> m_creatureWork{ 0 };
        std::atomic<uint32> m_playerWork{ 0 };
        std::atomic<uint32> m_queryMemo{ 0 };
        std::atomic<uint32> m_playerLimit{ 0 };
        std::atomic<uint32> m_queryLogUs{ 0 };
        std::atomic<bool> m_queryLogIncomplete{ false };
        std::atomic<bool> m_queryLogOn{ false };
        std::mutex m_logLock;
        FILE* m_log = nullptr;
        uint32 m_logFlushed = 0;
        std::atomic<uint32> m_nextUid{ 1 };
        mutable std::mutex m_loadLock;
        // map ids below 4096 are looked up without a lock
        std::array<std::atomic<NavGrid::MapData const*>, 4096> m_fast{};
        std::array<std::atomic<bool>, 4096> m_tried{};
        std::unordered_map<uint32, Entry> m_maps;
        std::unordered_map<uint32, Entry> m_models;
        std::unique_ptr<NavGrid::SharedCache> m_shared;
        NavGridStats m_stats;
};

#define sNavGridMgr NavGridManager::Instance()

#endif
