// The navigation grid engine in the server (Navigation.Engine 1): loads the grids of maps and transport models, checks
// them against their map index and the server's .map files, and gives every thread its decode cache and searcher.

#ifndef MANGOS_NAVGRID_MANAGER_H
#define MANGOS_NAVGRID_MANAGER_H

#include "Platform/Define.h"
#include "NavGrid/NavGridSearch.h"

#include <array>
#include <atomic>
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

// Loads the navigation grid of each map and transport model once and shares it with every thread and instance; gives
// each thread its decode cache and its searcher.
class NavGridManager
{
    public:
        static NavGridManager& Instance();

        void Configure(NavGridSettings const& settings);
        // the settings a reload may change: the creature cap and the wander step rule
        void Reconfigure(uint32 creatureLimit, float wanderStepLimit);
        NavGridSettings const& Settings() const { return m_settings; }
        uint32 CreatureLimit() const { return m_creatureLimit.load(std::memory_order_relaxed); }
        float WanderStepLimit() const { return m_wanderStepLimit.load(std::memory_order_relaxed); }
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
        std::atomic<uint32> m_nextUid{ 1 };
        mutable std::mutex m_loadLock;
        // map ids below 4096 are looked up without a lock
        std::array<std::atomic<NavGrid::MapData const*>, 4096> m_fast{};
        std::array<std::atomic<bool>, 4096> m_tried{};
        std::unordered_map<uint32, Entry> m_maps;
        std::unordered_map<uint32, Entry> m_models;
        std::unique_ptr<NavGrid::SharedCache> m_shared;
};

#define sNavGridMgr NavGridManager::Instance()

#endif
