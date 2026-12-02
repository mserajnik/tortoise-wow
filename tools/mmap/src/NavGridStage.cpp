#include "TileBuilder.h"
#include "MapBuilder.h"
#include "Maps/GridMapDefines.h"
#include "ClientNav.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>
#include <zlib.h>

// --navGrid DIR: the navigation grid's build; every tile's grid goes to the grid stage DIR/stage/MMM/MMMYYXX.ngs, and
// MapBuilder encodes each map from it
std::string gNavGridDir;

// fwrite's arguments to a gzip stream
static void gzWriteAll(gzFile f, const void* p, size_t size, size_t n)
{
    if (size * n)
        gzwrite(f, p, (unsigned)(size * n));
}

static void gridTriNormal(const float* v0, const float* v1, const float* v2, float* norm)
{
    float e0[3], e1[3];
    rcVsub(e0, v1, v0);
    rcVsub(e1, v2, v0);
    rcVcross(norm, e0, e1);
    rcVnormalize(norm);
}

namespace MMAP
{
    void TileBuilder::buildNavGridTile(uint32 mapID, uint32 tileX, uint32 tileY, MeshData& meshData, float bmin[3], float bmax[3])
    {
        char tileString[20];
        sprintf(tileString, "[Map %03i] [%02i,%02i]: ", mapID, tileX, tileY);

        float* tVerts = meshData.solidVerts.getCArray();
        int* tTris = meshData.solidTris.getCArray();
        int tTriCount = meshData.solidTris.size() / 3;

        float* lVerts = meshData.liquidVerts.getCArray();
        int lVertCount = meshData.liquidVerts.size() / 3;
        int* lTris = meshData.liquidTris.getCArray();
        int lTriCount = meshData.liquidTris.size() / 3;
        uint8* lTriAreas = meshData.liquidType.getCArray();

        const MapSettings* BuildSettings = MMAP::gMMapBuilderConfig.GetSettingsForMap(mapID);

        // the cells of the grid are the voxels of the navmesh tiles: GRID_SIZE / 2000 yd (GRID_SIZE / 1000 with
        // --bigBaseUnit), with a border of the agent radius plus 3 cells around the map tile
        const float BASE_UNIT_DIM = m_bigBaseUnit ? 0.533333f : 0.2666666f;
        const int VERTEX_PER_MAP = int(GRID_SIZE / BASE_UNIT_DIM + 0.5f);

        rcConfig config;
        memset(&config, 0, sizeof(rcConfig));

        rcVcopy(config.bmin, bmin);
        rcVcopy(config.bmax, bmax);

        bool continent = (mapID <= 1);
        float agentHeight = 1.5f;
        float agentRadius = 0.2f;
        const float agentMaxClimbModelTerrainTransition = BuildSettings != nullptr ? BuildSettings->agentMaxClimbModelTerrainTransition : 1.2f;
        const float agentMaxClimbTerrain = BuildSettings != nullptr ? BuildSettings->agentMaxClimbTerrain : 1.8f;

        if (!continent)
            agentRadius = 0.3f;

        config.cs = BASE_UNIT_DIM;
        // the heights in 0.1 yd steps on every map, from one lattice for every tile, so that geometry elsewhere in the
        // tile does not move them
        config.ch = 0.1f;
        float originY = floorf(bmin[1] / config.ch) * config.ch;
        if (originY > bmin[1])
            originY -= config.ch;
        bmin[1] = originY;
        config.bmin[1] = originY;
        config.walkableSlopeAngle = BuildSettings != nullptr ? BuildSettings->WalkableSlopeAngle : 75.0f;
        config.walkableHeight = (int)ceilf(agentHeight / config.ch);
        config.walkableRadius = (int)ceilf(agentRadius / config.cs);
        config.borderSize = config.walkableRadius + 3;
        int inWaterGround = config.walkableHeight;
        int stepForGroundInheriteWater = (int)ceilf(30.0f / config.ch);

        // One level and link grid for the whole tile with its border.
        MMAP::CnGrid cnGrid;
        const auto t0 = std::chrono::steady_clock::now();
        // room below the lowest vertex for levels that rest on an edge with the foot pyramid
        config.bmin[1] -= 10 * config.ch;
        bmin[1] = config.bmin[1];
        MMAP::CnWorld world;
        MMAP::CnConfig& cc = world.cfg;
        cc.radius = agentRadius;
        cc.height = agentHeight;
        cc.stepTransition = agentMaxClimbModelTerrainTransition;
        cc.stepOther = agentMaxClimbTerrain;
        cc.cosGround = cosf(52.0f / 180.0f * RC_PI);
        cc.cosSteepTerrain = cosf(config.walkableSlopeAngle / 180.0f * RC_PI);
        cc.cosSteepModel = cosf((BuildSettings != nullptr ? BuildSettings->WalkableSlopeAngleModels : 61.0f) / 180.0f * RC_PI);
        // a move the plain sweep refuses steps as the client does, by up to 1.2 yd (at most the pair's riser limit)
        cc.stepLift = 1.2f;
        // The client stands on a model triangle under the terrain as on any other; the terrain carries a level only
        // at its top, so no body passes through its surface.
        std::vector<uint8> triFlags(tTriCount), triCls(tTriCount);
        float norm[3];
        for (int i = 0; i < tTriCount; ++i)
        {
            const int* tri = &tTris[i * 3];
            gridTriNormal(&tVerts[tri[0] * 3], &tVerts[tri[1] * 3], &tVerts[tri[2] * 3], norm);
            const bool terrain = meshData.IsTerrainTriangle(i);
            uint8 cls = MMAP::CN_NONE;
            if (norm[1] > cc.cosGround)
                cls = MMAP::CN_GROUND;
            else if (norm[1] > (terrain ? cc.cosSteepTerrain : cc.cosSteepModel))
                cls = MMAP::CN_STEEP;
            triFlags[i] = (terrain ? MMAP::CN_TERRAIN : 0) | MMAP::CN_SUPPORT;
            triCls[i] = cls;
        }
        const int cells = VERTEX_PER_MAP + 2 * config.borderSize;
        const float gx = config.bmin[0] - config.borderSize * config.cs;
        const float gz = config.bmin[2] - config.borderSize * config.cs;
        const float margin = 1.0f;
        world.build(tVerts, tTris, tTriCount, triFlags.data(), triCls.data(),
                    gx - margin, gz - margin, gx + cells * config.cs + margin, gz + cells * config.cs + margin);
        MMAP::CnStats st;
        cnGrid.build(world, cells, gx, gz, config.cs, st);
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        printf("%s CLIENTNAV tris %d cells %ld hits %ld levels %ld links %ld fast %ld sweeps %ld oneway %ld sec %.1f (levels %.1f links %.1f)\n",
               tileString, (int)world.tris.size(), st.cells, st.hitTests, st.levels, st.links, st.fastLinks, st.sweeps, st.oneWay,
               sec, st.secLevels, st.secLinks);

        // The grid stage file DIR/stage/MMM/MMMYYXX.ngs, a gzip stream: header "NGS1" w border ox oz cs map x y nlevels,
        // a level count per cell (w*w bytes), per level its feet height t (float), an info byte (bits 0-3 the area,
        // NavMeshAreas, with the water classes of the navmesh; bit 4 terrain; bits 5-6 CnClass) and its four links
        // (partner index or 0xff), then the spawn exits (count, then cellA cellB sA sB each; none so far).
        char stageName[64];
        snprintf(stageName, sizeof(stageName), "/stage/%03u/%03u%02u%02u.ngs", mapID, mapID, tileY, tileX);
        const std::string stagePath = gNavGridDir + stageName;
        rcConfig wc;
        memcpy(&wc, &config, sizeof(rcConfig));
        wc.width = cnGrid.w;
        wc.height = cnGrid.w;
        wc.bmin[0] = cnGrid.ox;
        wc.bmin[2] = cnGrid.oz;
        wc.bmax[0] = wc.bmin[0] + wc.width * config.cs;
        wc.bmax[2] = wc.bmin[2] + wc.height * config.cs;
        rcHeightfield* liquids = rcAllocHeightfield();
        bool ok = liquids && rcCreateHeightfield(m_rcContext, *liquids, wc.width, wc.height, wc.bmin, wc.bmax, wc.cs, wc.ch);
        if (ok && lTriCount)
            ok = rcRasterizeTriangles(m_rcContext, lVerts, lVertCount, lTris, lTriAreas, lTriCount, *liquids, 0);
        gzFile df = ok ? gzopen(stagePath.c_str(), "wb1") : nullptr;
        if (!df)
        {
            printf("%s Failed writing the grid stage file %s\n", tileString, stagePath.c_str());
            m_mapBuilder->m_anyError.store(true);
        }
        else
        {
            const int w = cnGrid.w;
            const int32 hdr[2] = { w, (int32)config.borderSize };
            const float org[3] = { cnGrid.ox, cnGrid.oz, cnGrid.cs };
            const int32 id[4] = { (int32)mapID, (int32)tileX, (int32)tileY, (int32)cnGrid.levels.size() };
            gzWriteAll(df, "NGS1", 1, 4);
            gzWriteAll(df, hdr, sizeof(hdr), 1);
            gzWriteAll(df, org, sizeof(org), 1);
            gzWriteAll(df, id, sizeof(id), 1);
            std::vector<uint8> cnt((size_t)w * w);
            for (int c = 0; c < w * w; ++c)
                cnt[c] = (uint8)(cnGrid.start[c + 1] - cnGrid.start[c]);
            gzWriteAll(df, cnt.data(), 1, cnt.size());
            long nWater = 0;
            std::vector<uint8> rec;
            rec.reserve(cnGrid.levels.size() * 9);
            for (int c = 0; c < w * w; ++c)
            {
                const uint32 s0 = cnGrid.start[c], n = cnGrid.start[c + 1] - s0;
                // the water depth from the riser heights, or from the feet heights where two levels of the cell are
                // within a height step of each other
                bool useS = true;
                for (uint32 k = 1; useS && k < n; ++k)
                    if (cnGrid.levels[s0 + k].s <= cnGrid.levels[s0 + k - 1].s + config.ch)
                        useS = false;
                for (uint32 k = 0; k < n; ++k)
                {
                    const MMAP::CnLevel& L = cnGrid.levels[s0 + k];
                    const float ly = useS ? L.s : L.t;
                    const int y = rcClamp((int)floorf((ly - wc.bmin[1]) / wc.ch + 0.5f), 0, 0xffff);
                    unsigned char area = L.cls == MMAP::CN_GROUND ? AREA_GROUND : AREA_STEEP_SLOPE;
                    if (area == AREA_GROUND)
                        for (const rcSpan* ls = liquids->spans[c]; ls; ls = ls->next)
                        {
                            const int depth = (int)ls->smin - y;
                            if (depth <= stepForGroundInheriteWater && depth >= 0)
                            {
                                if (depth >= inWaterGround)
                                    area = ls->area;
                                else if (ls->area == AREA_WATER)
                                    area = AREA_WATER_TRANSITION;
                            }
                        }
                    nWater += area != AREA_GROUND && area != AREA_STEEP_SLOPE;
                    const uint8 info = (uint8)((area & 15) | (L.terrain ? 16 : 0) | ((L.cls & 3) << 5));
                    const uint8* tb = (const uint8*)&L.t;
                    rec.insert(rec.end(), tb, tb + 4);
                    rec.push_back(info);
                    rec.insert(rec.end(), L.con, L.con + 4);
                }
            }
            gzWriteAll(df, rec.data(), 1, rec.size());
            const int32 ne = 0;
            gzWriteAll(df, &ne, sizeof(ne), 1);
            const int prc = gzclose(df);
            printf("%s STAGE levels %zu water %ld exits %d rc %d\n", tileString, cnGrid.levels.size(), nWater, ne, prc);
        }
        rcFreeHeightField(liquids);
    }
}
