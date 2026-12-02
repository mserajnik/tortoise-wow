/*
 * This file is part of the CMaNGOS Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

#ifndef _MAP_BUILDER_H
#define _MAP_BUILDER_H

#include <array>
#include <atomic>
#include <mutex>
#include <vector>
#include <set>
#include <map>

#include "TerrainBuilder.h"
#include "IntermediateValues.h"

#include "TileBuilder.h"
#include "ClientSolids.h"
#include "IVMapManager.h"
#include "WorldModel.h"

#include "Recast.h"
#include "DetourNavMesh.h"

using namespace VMAP;
// G3D namespace typedefs conflicts with ACE typedefs

namespace MMAP
{
    typedef std::map<uint32, std::set<uint32>*> TileList;
    struct Tile
    {
        Tile() : chf(NULL), solid(NULL), cset(NULL), pmesh(NULL), dmesh(NULL) {}
        ~Tile()
        {
            rcFreeCompactHeightfield(chf);
            rcFreeContourSet(cset);
            rcFreeHeightField(solid);
            rcFreePolyMesh(pmesh);
            rcFreePolyMeshDetail(dmesh);
        }
        rcCompactHeightfield* chf;
        rcHeightfield* solid;
        rcContourSet* cset;
        rcPolyMesh* pmesh;
        rcPolyMeshDetail* dmesh;
    };

    class MapBuilder
    {
        friend class TileBuilder;

        public:
            MapBuilder(bool skipLiquid = false, bool skipContinents = false, bool skipJunkMaps = true, bool skipBattlegrounds = false, bool debugOutput = false, bool bigBaseUnit = false, bool quick = false, const char* offMeshFilePath = nullptr);
            ~MapBuilder();

            // builds all mmap tiles for the specified map id (ignores skip settings)
            void buildMap(uint32 mapID);

            // builds an mmap tile for the specified map and its mesh
            void buildSingleTile(uint32 mapID, uint32 tileX, uint32 tileY);

            // builds list of maps, then builds all of mmap tiles (based on the skip settings)
            void buildAllMaps();

            void WaitForAllTilesToBeBuild();

            void ShutdownAsyncBuilders();

            void StartupAsyncBuilders();

            bool IsBusy();

            bool HasErrors() const { return m_anyError.load(); }

            void buildGameObject(std::string modelName, uint32 displayId);
            void buildTransports();

            // --navGrid DIR: the navigation grid of one map (onlyMap) or of every map (-1), map after map: every tile's
            // grid (after the solid-model rule's survey) to DIR/stage, then the encoder with the verify, the map
            // index and the off-mesh report; the stage is deleted after each map
            void buildNavGrid(int onlyMap);
            // the navigation grids of the transport and elevator models, in model coordinates (DIR/goDDDDD_*.ngt)
            void buildTransportGrids();

            // the solid-model rule's (ClientSolids.h) decisions for a tile, or null when the map has none
            const CnTileSolids* solidsFor(uint32 mapID, uint32 tileX, uint32 tileY);
            // the creature spawns of a map (--spawns), as world x, y, z
            const std::vector<std::array<float, 3>>& spawnsFor(uint32 mapID) const;
            // takes one tile's survey; the last one of a map joins the map and queues the map's builds
            void addSurvey(uint32 mapID, CnSurvey&& survey);
            void pushTile(const TileInfo& tileInfo);
            void tileDone() { --m_pending; }

        private:
            // detect maps and tiles
            void discoverTiles();
            std::set<uint32>* getTileList(uint32 mapID);

            void buildNavMesh(uint32 mapID, dtNavMesh*& navMesh);

            void getTileBounds(uint32 tileX, uint32 tileY,
                               float* verts, int vertCount,
                               float* bmin, float* bmax);
            void getGridBounds(uint32 mapID, uint32& minX, uint32& minY, uint32& maxX, uint32& maxY);

            bool shouldSkipMap(uint32 mapID);
            bool isTransportMap(uint32 mapID);

            // queues the builds of a map's tiles; with the solid-model rule, a survey of every tile of the map
            // comes first
            void queueTiles(uint32 mapID, const std::vector<TileInfo>& builds);
            void waitForQueue();
            

            TileList m_tiles;
            TerrainBuilder* m_terrainBuilder;
            rcContext* m_rcContext;

            bool m_debugOutput;

            const char* m_offMeshFilePath;
            bool m_skipContinents;
            bool m_skipJunkMaps;
            bool m_skipBattlegrounds;
            bool m_quick;
            bool m_bigBaseUnit;

            std::atomic<bool> m_cancel;
            // Set by every failure that leaves a file of the run missing or
            // incomplete.
            std::atomic<bool> m_anyError;
            std::vector<TileBuilder*> workers;

            ProducerConsumerQueue<TileInfo> m_tileQueue;

            bool m_solidRule;
            std::atomic<int> m_pending;  // queued or running tiles
            std::mutex m_solidMutex;
            std::map<uint32, std::vector<CnSurvey>> m_surveys;
            std::map<uint32, uint32> m_surveysLeft;
            std::map<uint32, std::vector<TileInfo>> m_deferred;
            std::map<uint32, CnMapSolids> m_solids;
            std::map<uint32, std::vector<std::array<float, 3>>> m_spawns;
    };

    struct MapSettings
    {
        float agentMaxClimbModelTerrainTransition;
        float agentMaxClimbTerrain;
        float WalkableSlopeAngle;
        bool bIncludeLimitsOnRasterizeTriangles;
        float WalkableSlopeAngleModels;
    };

    class MapBuilderConfig
    {
    public:

        void LoadConfigIfExist();

        const MapSettings* GetSettingsForMap(int MapID) const;

    protected:
        std::map<int, MapSettings> SettingCollection;
    };

    extern MapBuilderConfig gMMapBuilderConfig;
}

#endif
