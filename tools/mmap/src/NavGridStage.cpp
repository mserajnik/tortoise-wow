#include "TileBuilder.h"
#include "MapBuilder.h"
#include "Maps/GridMapDefines.h"
#include "ClientNav.h"
#include "ClientSolids.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>
#include <zlib.h>

// --navGrid DIR: the navigation grid's build; every tile's grid goes to the grid stage DIR/stage/MMM/MMMYYXX.ngs, and
// MapBuilder encodes each map from it
std::string gNavGridDir;
// --spawns FILE: the creature spawns ("map x y z" per line) whose areas the solid-model rule keeps
std::string gSpawnsFile;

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

// an exit of a creature's spawn area: a one-way move from cell A at height sA to cell B at height sB (ClientSolids.h)
struct SolidExit { int cellA, cellB; float sA, sB; };

namespace MMAP
{
    // The name of the model a triangle of the tile belongs to (the solid-model rule's log).
    static std::string modelNameOf(const void* ctx, int src)
    {
        const MeshData& md = *static_cast<const MeshData*>(ctx);
        auto it = std::upper_bound(md.modelTriStart.begin(), md.modelTriStart.end(), src);
        if (it == md.modelTriStart.begin() || md.IsTerrainTriangle(src))
            return "terrain";
        return md.modelTriName[it - md.modelTriStart.begin() - 1];
    }

    void TileBuilder::surveyTile(uint32 mapID, uint32 tileX, uint32 tileY)
    {
        CnSurvey survey;
        survey.tileX = tileX;
        survey.tileY = tileY;

        MeshData meshData;
        m_terrainBuilder->loadMap(mapID, tileX, tileY, meshData);
        TerrainBuilder::cleanVertices(meshData.solidVerts, meshData.solidTris);
        TerrainBuilder::cleanVertices(meshData.liquidVerts, meshData.liquidTris);
        m_terrainBuilder->loadVMap(mapID, tileX, tileY, meshData);
        if (meshData.solidVerts.size() || meshData.liquidVerts.size())
        {
            G3D::Array<float> allVerts;
            allVerts.append(meshData.liquidVerts);
            allVerts.append(meshData.solidVerts);
            float bmin[3], bmax[3];
            m_mapBuilder->getTileBounds(tileX, tileY, allVerts.getCArray(), allVerts.size() / 3, bmin, bmax);
            buildNavGridTile(mapID, tileX, tileY, meshData, bmin, bmax, &survey);
        }
        m_terrainBuilder->unloadVMap(mapID, tileX, tileY);
        // every survey counts, also an empty one: the last one of the map starts the join
        m_mapBuilder->addSurvey(mapID, std::move(survey));
    }

    void TileBuilder::buildNavGridTile(uint32 mapID, uint32 tileX, uint32 tileY, MeshData& meshData, float bmin[3], float bmax[3],
                                       CnSurvey* survey)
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
        std::vector<SolidExit> solidExits;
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
        if (survey)
        {
            // the solid-model rule's first pass: the grid summed up for the map-wide join
            const auto s0 = std::chrono::steady_clock::now();
            CnSurveyParams sp;
            sp.border = config.borderSize;
            cnSurvey(world, cnGrid, sp, m_mapBuilder->spawnsFor(mapID), modelNameOf, &meshData, *survey);
            printf("%s SURVEY levels %u areas %d edges %zu ring %zu spawns %zu sec %.1f (grid %.1f)\n", tileString, survey->nLevels,
                   survey->nAreas, survey->edges.size(), survey->ring.size(), survey->spawnAt.size(),
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - s0).count(), sec);
            return;
        }
        // The solid-model rule (ClientSolids.h): the class of every level's area from the map-wide join; the levels
        // of the dropped areas leave the grid, and the areas a creature spawns in get one-way exits.
        std::vector<uint8> solidBits;
        {
            const CnTileSolids* sol = m_mapBuilder->solidsFor(mapID, tileX, tileY);
            std::vector<int> area;
            const int na = cnGrid.areas(area);
            if (!sol || sol->nAreas != na || sol->nLevels != (uint32)cnGrid.levels.size())
            {
                printf("%s SOLID no decision for this grid (levels %zu areas %d; decision levels %u areas %d)\n", tileString,
                       cnGrid.levels.size(), na, sol ? sol->nLevels : 0, sol ? sol->nAreas : -1);
                m_mapBuilder->m_anyError.store(true);
            }
            else
            {
                solidBits.resize(cnGrid.levels.size());
                for (size_t k = 0; k < cnGrid.levels.size(); ++k)
                    solidBits[k] = sol->cls[area[k]];
                // exits: moves out of an area a creature spawns in that the play area never enters, into an area
                // that keeps its levels, the ones into reached areas first; up to 4 per area, 3 yd apart, both cells
                // in the tile's own cells
                struct Cand { int area; uint32 from, to; bool reached; };
                std::vector<Cand> cand;
                const int b = config.borderSize, wv = cnGrid.w;
                auto own = [&](uint32 k)
                {
                    int lo = 0, hi = wv * wv;
                    while (hi - lo > 1) { const int mid = (lo + hi) / 2; if (cnGrid.start[mid] <= k) lo = mid; else hi = mid; }
                    const int i = lo % wv, j = lo / wv;
                    return i >= b && j >= b && i < wv - b && j < wv - b;
                };
                for (const MMAP::CnGrid::OneWay& o : cnGrid.oneway)
                    for (int dir = 0; dir < 2; ++dir)
                    {
                        if (!(dir ? o.g : o.f))
                            continue;
                        const uint32 from = dir ? o.b : o.a, to = dir ? o.a : o.b;
                        const uint8 cf = sol->cls[area[from]], ct = sol->cls[area[to]];
                        if (!(cf & MMAP::CS_SPAWN) || (cf & MMAP::CS_DROP) || (ct & MMAP::CS_DROP) || area[from] == area[to])
                            continue;
                        if (!own(from) || !own(to))
                            continue;
                        cand.push_back({ area[from], from, to, ct == 0 });
                    }
                std::stable_sort(cand.begin(), cand.end(), [](const Cand& x, const Cand& y) { return x.reached > y.reached; });
                std::vector<uint32> cellOf;
                cnGrid.cells(cellOf);
                std::vector<std::pair<int, uint32>> taken;  // area, cell
                for (const Cand& c : cand)
                {
                    int n = 0;
                    bool near = false;
                    const int ca = (int)cellOf[c.from];
                    for (const auto& t : taken)
                        if (t.first == c.area)
                        {
                            ++n;
                            const float dx = (float)((int)t.second % wv - ca % wv), dz = (float)((int)t.second / wv - ca / wv);
                            near = near || (dx * dx + dz * dz) * config.cs * config.cs < 9.0f;
                        }
                    if (n >= 4 || near)
                        continue;
                    taken.push_back({ c.area, (uint32)ca });
                    solidExits.push_back({ ca, (int)cellOf[c.to], cnGrid.levels[c.from].s, cnGrid.levels[c.to].s });
                }
            }
        }
        if (!solidBits.empty())
        {
            std::vector<uint8> drop(cnGrid.levels.size(), 0);
            long nd = 0;
            for (size_t k = 0; k < drop.size(); ++k)
                if (solidBits[k] & MMAP::CS_DROP)
                {
                    drop[k] = 1;
                    ++nd;
                }
            if (nd)
                cnGrid.dropLevels(drop);
            printf("%s SOLID dropped %ld levels, %zu exits from spawn areas\n", tileString, nd, solidExits.size());
        }
        printf("%s CLIENTNAV tris %d cells %ld hits %ld levels %ld links %ld fast %ld sweeps %ld oneway %ld sec %.1f (levels %.1f links %.1f)\n",
               tileString, (int)world.tris.size(), st.cells, st.hitTests, st.levels, st.links, st.fastLinks, st.sweeps, st.oneWay,
               sec, st.secLevels, st.secLinks);

        // The grid stage file DIR/stage/MMM/MMMYYXX.ngs, a gzip stream: header "NGS1" w border ox oz cs map x y nlevels,
        // a level count per cell (w*w bytes), per level its feet height t (float), an info byte (bits 0-3 the area,
        // NavMeshAreas, with the water classes of the navmesh; bit 4 terrain; bits 5-6 CnClass) and its four links
        // (partner index or 0xff), then the spawn exits (count, then cellA cellB sA sB each) and the swim links
        // (count, then CnSwim each).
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
                    // A steep slope under water at least the agent height deep is swim only, as flat ground there is;
                    // under shallow water it stays steep ground, since a water transition would open it to walkers.
                    const bool steep = area == AREA_STEEP_SLOPE;
                    for (const rcSpan* ls = liquids->spans[c]; ls; ls = ls->next)
                    {
                        const int depth = (int)ls->smin - y;
                        if (depth <= stepForGroundInheriteWater && depth >= 0)
                        {
                            if (depth >= inWaterGround)
                                area = ls->area;
                            else if (!steep && ls->area == AREA_WATER)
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
            const int32 ne = (int32)solidExits.size();
            gzWriteAll(df, &ne, sizeof(ne), 1);
            for (const SolidExit& x : solidExits)
            {
                const int32 cc2[2] = { x.cellA, x.cellB };
                const float ss[2] = { x.sA, x.sB };
                gzWriteAll(df, cc2, sizeof(cc2), 1);
                gzWriteAll(df, ss, sizeof(ss), 1);
            }
            // the swim links (count, then cell, level, direction, partner level and a pad byte each), from the water
            // surfaces of the liquid heightfield (the water class only: water and ocean; the swimmer's depth is the
            // server's IsSwimmable radius, 1.5 yd)
            std::vector<MMAP::CnSwim> swims;
            {
                std::vector<uint32> lstart((size_t)w * w + 1, 0);
                std::vector<float> ltop;
                for (int c = 0; c < w * w; ++c)
                {
                    lstart[c] = (uint32)ltop.size();
                    const size_t first = ltop.size();
                    for (const rcSpan* ls = liquids->spans[c]; ls; ls = ls->next)
                        if (ls->area == AREA_WATER)
                            ltop.push_back(wc.bmin[1] + ls->smax * wc.ch);
                    std::sort(ltop.begin() + first, ltop.end());
                }
                lstart[(size_t)w * w] = (uint32)ltop.size();
                cnGrid.swimLinks(world, lstart, ltop, 1.5f, swims, st);
            }
            const int32 nsw = (int32)swims.size();
            gzWriteAll(df, &nsw, sizeof(nsw), 1);
            if (nsw)
                gzWriteAll(df, swims.data(), sizeof(MMAP::CnSwim), swims.size());
            const int prc = gzclose(df);
            printf("%s STAGE levels %zu water %ld exits %d swim %d (tried %ld, exits %ld, across cells %ld, %.1f s) rc %d\n", tileString,
                   cnGrid.levels.size(), nWater, ne, nsw / 2, st.swimTried, st.swimExits, st.swimGaps, st.secSwim, prc);
        }
        rcFreeHeightField(liquids);
    }

    // The navigation grid of a transport or elevator model (MapBuilder::buildTransportGrids): the client-rule grid of
    // the model's triangles alone, in model coordinates (Recast order, as the world's), cut into the tiles of the world's
    // lattice that the model covers, written as grid stage files STAGEDIR/goDDDDD_AA_BB.ngs with the display id as
    // the map; no terrain, liquid, solid-model rule or spawn exits. Returns the number of tiles written.
    int buildModelGridStage(const float* verts, int nverts, const int* tris, int ntris, uint32 displayId, const std::string& stageDir)
    {
        const float cs = 0.2666666f;
        const float tileSize = 533.33333f;
        const int TILE = 2000, border = 5;
        MMAP::CnWorld world;
        MMAP::CnConfig& cc = world.cfg;
        cc.radius = 0.3f;
        cc.height = 1.5f;
        cc.stepTransition = 1.2f;
        cc.stepOther = 1.8f;
        cc.cosGround = cosf(52.0f / 180.0f * RC_PI);
        cc.cosSteepTerrain = cosf(75.0f / 180.0f * RC_PI);
        cc.cosSteepModel = cosf(61.0f / 180.0f * RC_PI);
        cc.stepLift = 1.2f;
        std::vector<uint8> flags(ntris), cls(ntris);
        float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
        for (int v = 0; v < nverts; ++v)
            for (int a = 0; a < 3; ++a)
            {
                lo[a] = std::min(lo[a], verts[v * 3 + a]);
                hi[a] = std::max(hi[a], verts[v * 3 + a]);
            }
        float norm[3];
        for (int i = 0; i < ntris; ++i)
        {
            const int* tri = &tris[i * 3];
            gridTriNormal(&verts[tri[0] * 3], &verts[tri[1] * 3], &verts[tri[2] * 3], norm);
            cls[i] = norm[1] > cc.cosGround ? MMAP::CN_GROUND : norm[1] > cc.cosSteepModel ? MMAP::CN_STEEP : MMAP::CN_NONE;
            flags[i] = MMAP::CN_SUPPORT;
        }
        int written = 0;
        printf("[GO %05u] %d triangles, box %.1f %.1f %.1f to %.1f %.1f %.1f\n", displayId, ntris, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        for (int tix = (int)floorf(lo[0] / tileSize); tix <= (int)floorf(hi[0] / tileSize); ++tix)
            for (int tiz = (int)floorf(lo[2] / tileSize); tiz <= (int)floorf(hi[2] / tileSize); ++tiz)
            {
                const int cells = TILE + 2 * border;
                const float gx = tix * tileSize - border * cs, gz = tiz * tileSize - border * cs;
                MMAP::CnWorld w2;
                w2.cfg = cc;
                w2.build(verts, tris, ntris, flags.data(), cls.data(), gx - 1.0f, gz - 1.0f, gx + cells * cs + 1.0f, gz + cells * cs + 1.0f);
                MMAP::CnGrid grid;
                MMAP::CnStats st;
                grid.build(w2, cells, gx, gz, cs, st);
                if (grid.levels.empty())
                    continue;
                char name[64];
                snprintf(name, sizeof(name), "/go%05u_%02d_%02d.ngs", displayId, tix + 32, tiz + 32);
                gzFile df = gzopen((stageDir + name).c_str(), "wb1");
                if (!df)
                    continue;
                const int32 hdr[2] = { cells, border };
                const float org[3] = { grid.ox, grid.oz, grid.cs };
                const int32 id[4] = { (int32)displayId, 31 - tix, 31 - tiz, (int32)grid.levels.size() };
                gzWriteAll(df, "NGS1", 1, 4);
                gzWriteAll(df, hdr, sizeof(hdr), 1);
                gzWriteAll(df, org, sizeof(org), 1);
                gzWriteAll(df, id, sizeof(id), 1);
                std::vector<uint8> cnt((size_t)cells * cells);
                for (int c = 0; c < cells * cells; ++c)
                    cnt[c] = (uint8)(grid.start[c + 1] - grid.start[c]);
                gzWriteAll(df, cnt.data(), 1, cnt.size());
                std::vector<uint8> rec;
                rec.reserve(grid.levels.size() * 9);
                for (const MMAP::CnLevel& L : grid.levels)
                {
                    const uint8 area = L.cls == MMAP::CN_GROUND ? AREA_GROUND : AREA_STEEP_SLOPE;
                    const uint8 info = (uint8)((area & 15) | ((L.cls & 3) << 5));
                    const uint8* tb = (const uint8*)&L.t;
                    rec.insert(rec.end(), tb, tb + 4);
                    rec.push_back(info);
                    rec.insert(rec.end(), L.con, L.con + 4);
                }
                gzWriteAll(df, rec.data(), 1, rec.size());
                const int32 ne = 0;
                gzWriteAll(df, &ne, sizeof(ne), 1);
                gzclose(df);
                printf("[GO %05u] tile %d,%d: %zu levels\n", displayId, tix, tiz, grid.levels.size());
                ++written;
            }
        return written;
    }
}
