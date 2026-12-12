// The navigation grid's encoder: from the grid stage of a map's tiles to the tile files, the map index and the
// verify (moved from the option B prototype's b9enc4.cpp).
#include "NavGridData.h"
#include "NavGridFormat.h"
#include "NavGridQuant.h"
#include "NavGridMap.h"
#include "NavGridPieces.h"
#include "NavGridEncoder.h"
#include <algorithm>
#include <atomic>
#include <dirent.h>
#include <map>
#include <mutex>
#include <numeric>
#include <sys/stat.h>
#include <thread>
#include <tuple>

using namespace NavGrid;

static const float LINK_TOL = 0.05f;
static const float DERIVE_TOL = 0.02f;
static int gCap = PIECE_CAP;
static int gQuant = 8;      // steepness by majority per sheet of each Q x Q block (0: exact)
static std::atomic<long> gQuantSteep{ 0 }, gQuantGround{ 0 }, gQuantKept{ 0 }, gQuantBarrier{ 0 };

// the grid stage as the encoder reads it: steepness quantized (NavGridQuant.h)
static void prepareStage(Dump& d)
{
    if (gQuant <= 0)
        return;
    long ns = 0, ng = 0, nk = 0, nb = 0;
    NavGrid::quantSteep(d, gQuant, ns, ng, nk, nb);
    gQuantSteep += ns;
    gQuantGround += ng;
    gQuantKept += nk;
    gQuantBarrier += nb;
}

struct TileId
{
    int tix, tiz;
    std::string path;
};

// The islands (NG 26), Recast's minimum region area for the grid. Recast drops every set of joined regions of fewer
// than minRegionArea spans (900 on live's tiles) that does not reach its tile's border, and Detour then puts a unit
// that stands there on the polygon below or beside it; the grid's tiny islands (the wall foot strips, crate and
// barrel tops, lamp posts) instead caught units that stood next to them. An island here is a set of levels that the
// walk links, the swim links and the spawn exits join, with no link to or from any other level; one of fewer than
// gIsl.minLevels levels leaves the grid unless a creature spawn stands on it (the level the search's locate picks for
// the spawn, with ties within ISLAND_TIE) or an off-mesh line may end on it (a level within the line's radius across
// and 2 yd up or down). An island that crosses a tile edge counts with its levels and links in every tile it covers
// (crossTileIslands); one that leaves the tile by a link the map-wide count does not follow (a swim link, a partner
// outside the stage) stays. Every place a walk can reach keeps its levels, as a walk reaches it over links.
static const float ISLAND_TIE = 0.05f;
static const int ISLAND_BUCKETS = 8;
static const int gIslandBounds[ISLAND_BUCKETS] = { 1, 2, 4, 10, 30, 100, 300, 1 << 30 };  // lower bounds of the sizes
struct IslandRules
{
    int minLevels = 0;
    std::vector<std::array<float, 3>> spawns;
    std::vector<std::array<float, 4>> offEnds;  // world x, y, z and the line's radius
};
static IslandRules gIsl;
struct IslandStats
{
    std::atomic<long> dropped[ISLAND_BUCKETS] = {}, droppedLevels[ISLAND_BUCKETS] = {};
    std::atomic<long> keptSpawn{ 0 }, keptSpawnLevels{ 0 }, keptOff{ 0 }, keptEdge{ 0 }, keptEdgeLevels{ 0 };
    // the islands that cross tile edges and leave the grid, their parts in the tiles and their levels
    long across = 0, acrossParts = 0, acrossLevels = 0;
    // the dropped levels by the gap to the highest level that stays below them in their cell (none, up to 0.5, 1.8, 5,
    // more), and those whose cell keeps no level at all
    std::atomic<long> below[5] = {}, emptyCells{ 0 };
};
static IslandStats gIslSt;

static int islandBucket(long n)
{
    int b = 0;
    while (b + 1 < ISLAND_BUCKETS && n >= gIslandBounds[b + 1])
        ++b;
    return b;
}

// the flags of findIslands: a creature spawn stands on the level, an off-mesh line may end on it, it has a link into
// the border ring that the map-wide count does not follow, it has a walk link into the ring (followed), the level
// leaves the grid
enum IslandFlag : uint8_t { IF_SPAWN = 1, IF_OFFMESH = 2, IF_RING = 4, IF_RINGWALK = 16, IF_DROP = 8 };

// a walk link from an own level k into the border ring, with both cells as map-wide keys (cellKey) and both heights
struct RingLink
{
    uint32_t k;
    uint64_t own, far;
    float tOwn, tFar;
};
static uint64_t cellKey(int GX, int GZ) { return ((uint64_t)(uint32_t)GX << 32) | (uint32_t)GZ; }

// The islands of tile (tix, tiz)'s grid stage: par holds each own level's root (the smallest level of its set), size
// the set's size at its root, and flag the IslandFlag reasons (at the root for the whole set); ring, if given, gets
// the walk links into the border ring.
static void findIslands(const Dump& d, int tix, int tiz, std::vector<uint32_t>& par, std::vector<uint32_t>& size,
                        std::vector<uint8_t>& flag, std::vector<RingLink>* ring)
{
    const int w = d.w, b = d.border;
    const uint32_t nl = (uint32_t)d.levels.size();
    auto ownCell = [&](int c) { return d.own(c % w, c / w); };
    par.resize(nl);
    std::iota(par.begin(), par.end(), 0);
    flag.assign(nl, 0);
    auto find = [&](uint32_t x) {
        while (par[x] != x)
        {
            par[x] = par[par[x]];
            x = par[x];
        }
        return x;
    };
    const int GX0 = (tix + 32) * TILE_CELLS - b, GZ0 = (tiz + 32) * TILE_CELLS - b;
    // a link between level ka of cell ca and level kb of cell cb (kb < 0: a partner outside the stage); walk: a walk
    // link, with dir its direction from ca
    auto link = [&](int ca, int64_t ka, int cb, int64_t kb, bool walk, int dir) {
        const bool oa = ka >= 0 && ownCell(ca), ob = kb >= 0 && ownCell(cb);
        if (oa && ob)
        {
            const uint32_t ra = find((uint32_t)ka), rb = find((uint32_t)kb);
            if (ra != rb)
                par[std::max(ra, rb)] = std::min(ra, rb);
        }
        else if (oa)
        {
            if (!walk || kb < 0)
                flag[ka] |= IF_RING;
            else
            {
                flag[ka] |= IF_RINGWALK;
                if (ring)
                    ring->push_back({ (uint32_t)ka, cellKey(GX0 + ca % w, GZ0 + ca / w), cellKey(GX0 + cb % w, GZ0 + cb / w),
                                      d.levels[ka].t, d.levels[kb].t });
            }
        }
        else if (ob)
        {
            // a ring level's walk link into the tile counts through the own level's link back, if it has one
            const uint8_t back = walk ? d.levels[kb].con[(dir + 2) & 3] : 0xff;
            flag[kb] |= back != 0xff && d.start[ca] + back == (uint32_t)ka ? IF_RINGWALK : IF_RING;
        }
    };
    for (int c = 0; c < w * w; ++c)
    {
        const int i = c % w, j = c / w;
        for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            for (int dir = 0; dir < 4; ++dir)
            {
                const uint8_t nk = d.levels[k].con[dir];
                if (nk == 0xff)
                    continue;
                const int ni = i + dirX(dir), nj = j + dirZ(dir);
                if (ni < 0 || nj < 0 || ni >= w || nj >= w || nk >= d.count(ni + nj * w))
                    link(c, k, -1, -1, true, dir);
                else
                    link(c, k, ni + nj * w, d.start[ni + nj * w] + nk, true, dir);
            }
    }
    for (const DSwim& x : d.swims)
    {
        const int ni = x.cell % w + dirX(x.dir) * x.gap, nj = x.cell / w + dirZ(x.dir) * x.gap;
        const int64_t ka = d.start[x.cell] + x.k;
        if (ni < 0 || nj < 0 || ni >= w || nj >= w || x.kb >= d.count(ni + nj * w))
            link(x.cell, ka, -1, -1, false, 0);
        else
            link(x.cell, ka, ni + nj * w, d.start[ni + nj * w] + x.kb, false, 0);
    }
    // the spawn exits (one-way moves out of a spawn area): their levels as pass A matches them
    for (const DExit& x : d.exits)
    {
        auto lvl = [&](int cell, float s) -> int64_t {
            if (cell < 0 || cell >= w * w)
                return -1;
            int64_t best = -1;
            float bd = 0.6f;
            for (uint32_t k = d.start[cell]; k < d.start[cell + 1]; ++k)
                if (fabsf(d.levels[k].t - s) < bd)
                {
                    bd = fabsf(d.levels[k].t - s);
                    best = k;
                }
            return best;
        };
        const int64_t ka = lvl(x.cellA, x.sA), kb = lvl(x.cellB, x.sB);
        if (ka >= 0)
            link(x.cellA, ka, kb >= 0 ? x.cellB : -1, kb, false, 0);
        else if (kb >= 0)
            link(x.cellB, kb, -1, -1, false, 0);
    }
    // the dump's cell coordinates of a world position: (X, Z) in cells, with the fraction
    const double gx0 = (double)(tix + 32) * TILE_CELLS - b, gz0 = (double)(tiz + 32) * TILE_CELLS - b;
    const int R = (int)ceil(5.0 / CELL);
    std::vector<std::pair<float, uint32_t>> cand;
    for (const auto& p : gIsl.spawns)
    {
        const double X = p[1] / CELL + 64000 - gx0, Z = p[0] / CELL + 64000 - gz0;
        if (X < -R || Z < -R || X > w + R || Z > w + R)
            continue;
        const int cx = (int)floor(X), cz = (int)floor(Z);
        // the search's locate: the level nearest in 3D within 5 yd across and 10 yd up or down
        float bd = 1e30f;
        cand.clear();
        for (int dz = -R; dz <= R; ++dz)
            for (int dx = -R; dx <= R; ++dx)
            {
                const int i = cx + dx, j = cz + dz;
                if (i < 0 || j < 0 || i >= w || j >= w)
                    continue;
                const double qx = std::min(std::max(X, (double)i), i + 1.0), qz = std::min(std::max(Z, (double)j), j + 1.0);
                const float across = (float)(hypot(qx - X, qz - Z) * CELL);
                if (across > 5.0f || across > bd + ISLAND_TIE)
                    continue;
                for (uint32_t k = d.start[i + j * w]; k < d.start[i + j * w + 1]; ++k)
                {
                    const DLevel& L = d.levels[k];
                    if (!navFlags(L.area()) || fabsf(L.t - p[2]) > 10.0f)
                        continue;
                    const float dist = sqrtf(across * across + (L.t - p[2]) * (L.t - p[2]));
                    if (dist <= bd + ISLAND_TIE)
                    {
                        bd = std::min(bd, dist);
                        if (d.own(i, j))
                            cand.push_back({ dist, k });
                    }
                }
            }
        for (const auto& q : cand)
            if (q.first <= bd + ISLAND_TIE)
                flag[q.second] |= IF_SPAWN;
    }
    for (const auto& p : gIsl.offEnds)
    {
        const double X = p[1] / CELL + 64000 - gx0, Z = p[0] / CELL + 64000 - gz0;
        const int Rr = (int)ceil(p[3] / CELL) + 1;
        if (X < -Rr || Z < -Rr || X > w + Rr || Z > w + Rr)
            continue;
        const int cx = (int)floor(X), cz = (int)floor(Z);
        for (int dz = -Rr; dz <= Rr; ++dz)
            for (int dx = -Rr; dx <= Rr; ++dx)
            {
                const int i = cx + dx, j = cz + dz;
                if (i < 0 || j < 0 || i >= w || j >= w || !d.own(i, j) || hypot(i + 0.5 - X, j + 0.5 - Z) * CELL > p[3] + CELL)
                    continue;
                for (uint32_t k = d.start[i + j * w]; k < d.start[i + j * w + 1]; ++k)
                    if (fabsf(d.levels[k].t - p[2]) <= 2.0f)
                        flag[k] |= IF_OFFMESH;
            }
    }
    // the islands' sizes and reasons to stay, at their roots; par holds each own level's root from here on
    size.assign(nl, 0);
    for (int c = 0; c < w * w; ++c)
        if (ownCell(c))
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                const uint32_t r = find(k);
                par[k] = r;
                ++size[r];
                flag[r] |= flag[k] & (IF_SPAWN | IF_OFFMESH | IF_RING | IF_RINGWALK);
            }
}

// The islands that cross tile edges: every tile's sets of fewer than gIsl.minLevels levels that reach into the border
// ring by walk links only, joined over those links to the neighbours' sets (the ring level is the neighbour's own
// level at the same height within LINK_TOL); a joined set leaves the grid when it has fewer than gIsl.minLevels levels
// in all and no link to a larger set, to a kept one or to a level the count does not find. drop gets per tile the
// roots of the sets that leave.
static void crossTileIslands(const std::vector<TileId>& list, int threads, std::map<std::pair<int, int>, std::vector<uint32_t>>& drop)
{
    struct Part { int tix, tiz; uint32_t root, size; };
    struct End { uint64_t cell; float t; uint32_t part; };
    struct Far { uint32_t part; uint64_t cell; float t; };
    std::vector<Part> parts;
    std::vector<End> ends;
    std::vector<Far> fars;
    std::mutex mu;
    std::atomic<size_t> next(0);
    std::vector<std::thread> th;
    for (int t = 0; t < threads; ++t)
        th.emplace_back([&] {
            std::vector<uint32_t> par, size;
            std::vector<uint8_t> flag;
            std::vector<RingLink> ring;
            for (;;)
            {
                const size_t i = next++;
                if (i >= list.size())
                    break;
                Dump d;
                if (!d.read(list[i].path))
                    continue;
                ring.clear();
                findIslands(d, list[i].tix, list[i].tiz, par, size, flag, &ring);
                auto cand = [&](uint32_t r) {
                    return size[r] < (uint32_t)gIsl.minLevels && (flag[r] & IF_RINGWALK) && !(flag[r] & (IF_SPAWN | IF_OFFMESH | IF_RING));
                };
                std::map<uint32_t, uint32_t> local;  // root, the part's index in this tile
                std::vector<Part> lp;
                std::vector<End> le;
                std::vector<Far> lf;
                for (const RingLink& x : ring)
                {
                    const uint32_t r = par[x.k];
                    if (!cand(r))
                        continue;
                    auto it = local.find(r);
                    if (it == local.end())
                    {
                        it = local.emplace(r, (uint32_t)lp.size()).first;
                        lp.push_back({ list[i].tix, list[i].tiz, r, size[r] });
                    }
                    le.push_back({ x.own, x.tOwn, it->second });
                    lf.push_back({ it->second, x.far, x.tFar });
                }
                std::lock_guard<std::mutex> g(mu);
                const uint32_t base = (uint32_t)parts.size();
                parts.insert(parts.end(), lp.begin(), lp.end());
                for (End& e : le)
                {
                    e.part += base;
                    ends.push_back(e);
                }
                for (Far& f : lf)
                {
                    f.part += base;
                    fars.push_back(f);
                }
            }
        });
    for (auto& t : th)
        t.join();
    std::sort(ends.begin(), ends.end(), [](const End& a, const End& b) { return a.cell != b.cell ? a.cell < b.cell : a.t < b.t; });
    std::vector<uint32_t> up(parts.size());
    std::iota(up.begin(), up.end(), 0);
    auto find = [&](uint32_t x) {
        while (up[x] != x)
        {
            up[x] = up[up[x]];
            x = up[x];
        }
        return x;
    };
    std::vector<uint8_t> anchored(parts.size(), 0);
    for (const Far& f : fars)
    {
        auto it = std::lower_bound(ends.begin(), ends.end(), f.cell, [](const End& e, uint64_t c) { return e.cell < c; });
        int64_t best = -1;
        float bd = LINK_TOL;
        for (; it != ends.end() && it->cell == f.cell; ++it)
            if (fabsf(it->t - f.t) <= bd)
            {
                bd = fabsf(it->t - f.t);
                best = it->part;
            }
        if (best < 0)
        {
            anchored[f.part] = 1;
            continue;
        }
        const uint32_t a = find(f.part), b = find((uint32_t)best);
        if (a != b)
            up[std::max(a, b)] = std::min(a, b);
    }
    std::vector<uint64_t> total(parts.size(), 0);
    std::vector<uint8_t> keep(parts.size(), 0);
    for (uint32_t q = 0; q < parts.size(); ++q)
    {
        const uint32_t r = find(q);
        total[r] += parts[q].size;
        keep[r] |= anchored[q];
    }
    for (uint32_t q = 0; q < parts.size(); ++q)
    {
        const uint32_t r = find(q);
        if (keep[r] || total[r] >= (uint64_t)gIsl.minLevels)
            continue;
        drop[{ parts[q].tix, parts[q].tiz }].push_back(parts[q].root);
        gIslSt.acrossParts++;
        gIslSt.acrossLevels += parts[q].size;
        gIslSt.across += r == q;
    }
    for (auto& kv : drop)
        std::sort(kv.second.begin(), kv.second.end());
}

// Removes the islands of tile (tix, tiz) from its grid stage; across: the roots of its sets that cross a tile edge
// and leave (crossTileIslands); count: add them to gIslSt (once per tile).
static void dropIslands(Dump& d, int tix, int tiz, const std::vector<uint32_t>* across, bool count)
{
    if (gIsl.minLevels <= 0)
        return;
    const int w = d.w;
    const uint32_t nl = (uint32_t)d.levels.size();
    auto ownCell = [&](int c) { return d.own(c % w, c / w); };
    std::vector<uint32_t> par, size;
    std::vector<uint8_t> flag;
    findIslands(d, tix, tiz, par, size, flag, nullptr);
    long nd = 0;
    for (int c = 0; c < w * w; ++c)
        if (ownCell(c))
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                const uint32_t r = par[k];
                if (size[r] >= (uint32_t)gIsl.minLevels)
                    continue;
                uint8_t keep = flag[r] & (IF_SPAWN | IF_OFFMESH | IF_RING);
                const bool ringWalk = flag[r] & IF_RINGWALK;
                if (!keep && ringWalk && !(across && std::binary_search(across->begin(), across->end(), r)))
                    keep = IF_RING;
                if (!keep)
                {
                    flag[k] |= IF_DROP;
                    ++nd;
                }
                if (count && r == k)
                {
                    const int bk = islandBucket(size[r]);
                    if (!keep)
                    {
                        if (!ringWalk)
                        {
                            gIslSt.dropped[bk]++;
                            gIslSt.droppedLevels[bk] += size[r];
                        }
                    }
                    else if (keep & IF_SPAWN)
                    {
                        gIslSt.keptSpawn++;
                        gIslSt.keptSpawnLevels += size[r];
                    }
                    else if (keep & IF_OFFMESH)
                        gIslSt.keptOff++;
                    else
                    {
                        gIslSt.keptEdge++;
                        gIslSt.keptEdgeLevels += size[r];
                    }
                }
            }
    std::vector<uint32_t>().swap(size);
    std::vector<uint32_t>().swap(par);
    if (!nd)
        return;
    if (count)
        for (int c = 0; c < w * w; ++c)
        {
            bool any = false, keepsOne = false;
            float lastKept = NAN;
            for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            {
                // levels ascend by height within a cell
                if (!(flag[k] & IF_DROP))
                {
                    keepsOne = true;
                    lastKept = d.levels[k].t;
                    continue;
                }
                any = true;
                const float gap = d.levels[k].t - lastKept;
                gIslSt.below[std::isnan(lastKept) ? 0 : gap <= 0.5f ? 1 : gap <= 1.8f ? 2 : gap <= 5.0f ? 3 : 4]++;
            }
            if (any && !keepsOne)
                gIslSt.emptyCells++;
        }
    // the grid without the dropped levels: each level's slot in its cell after the drop, the links' partner slots and
    // the swim links renumbered, then the levels compacted in place
    std::vector<uint8_t> slot(nl, 0xff);
    for (int c = 0; c < w * w; ++c)
    {
        uint8_t sl = 0;
        for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            if (!(flag[k] & IF_DROP))
                slot[k] = sl++;
    }
    for (int c = 0; c < w * w; ++c)
    {
        const int i = c % w, j = c / w;
        for (uint32_t k = d.start[c]; k < d.start[c + 1]; ++k)
            for (int dir = 0; dir < 4; ++dir)
            {
                uint8_t& nk = d.levels[k].con[dir];
                if (nk == 0xff)
                    continue;
                const int ni = i + dirX(dir), nj = j + dirZ(dir);
                if (ni < 0 || nj < 0 || ni >= w || nj >= w || nk >= d.count(ni + nj * w))
                    continue;
                nk = slot[d.start[ni + nj * w] + nk];
            }
    }
    size_t ns = 0;
    for (size_t q = 0; q < d.swims.size(); ++q)
    {
        DSwim x = d.swims[q];
        const uint32_t ka = d.start[x.cell] + x.k;
        if (flag[ka] & IF_DROP)
            continue;
        const int ni = x.cell % w + dirX(x.dir) * x.gap, nj = x.cell / w + dirZ(x.dir) * x.gap;
        if (ni >= 0 && nj >= 0 && ni < w && nj < w && x.kb < d.count(ni + nj * w))
        {
            const uint32_t kb = d.start[ni + nj * w] + x.kb;
            if (flag[kb] & IF_DROP)
                continue;
            x.kb = slot[kb];
        }
        x.k = slot[ka];
        d.swims[ns++] = x;
    }
    d.swims.resize(ns);
    uint32_t m = 0;
    for (int c = 0; c < w * w; ++c)
    {
        const uint32_t s0 = d.start[c], s1 = d.start[c + 1];
        d.start[c] = m;
        for (uint32_t k = s0; k < s1; ++k)
            if (!(flag[k] & IF_DROP))
                d.levels[m++] = d.levels[k];
    }
    d.start[w * w] = m;
    d.levels.resize(m);
    d.swimStart.assign(d.levels.size() + 1, 0);
    for (const DSwim& x : d.swims)
        d.swimStart[d.start[x.cell] + x.k + 1]++;
    for (size_t q = 0; q < d.levels.size(); ++q)
        d.swimStart[q + 1] += d.swimStart[q];
}

// the area as stored: a level a model carries keeps its model area (ground 2, steep 4), so the data tells terrain
// from models (the wander step rule the owner may want needs it)
static uint8_t storedArea(const DLevel& L)
{
    const uint8_t a = L.area();
    if (!L.terrain())
    {
        if (a == A_GROUND)
            return A_GROUND_MODEL;
        if (a == A_STEEP)
            return A_STEEP_MODEL;
    }
    return a;
}

struct EdgeLine
{
    std::vector<uint32_t> start;
    std::vector<float> t;
    std::vector<uint8_t> con;
    std::vector<uint8_t> ter;  // the level is terrain
    std::vector<uint32_t> pc;
    std::vector<uint32_t> bstart;
    std::vector<float> bt;
    // ngswim: per edge level (sstart, size levels + 1) the heights of its swim partners in the ring across the edge
    std::vector<uint32_t> sstart;
    std::vector<float> sbt;
};
struct EdgeInfo
{
    bool have = false;
    EdgeLine east, north;
};

static void edgeLine(const OwnView& o, const std::vector<int32_t>& piece, bool east, EdgeLine& e)
{
    e.start.assign(1, 0);
    e.bstart.assign(1, 0);
    e.sstart.assign(1, 0);
    for (int q = 0; q < TILE_CELLS; ++q)
    {
        const int i = east ? TILE_CELLS - 1 : q, j = east ? q : TILE_CELLS - 1;
        const int dir = east ? 2 : 1;
        const int bi = east ? i + 1 : i, bj = east ? j : j + 1;
        const int bc = (bi + o.b) + (bj + o.b) * o.d.w;
        for (uint32_t k = 0; k < o.n(i, j); ++k)
        {
            const DLevel& L = o.L(i, j, k);
            e.t.push_back(L.t);
            e.con.push_back(L.con[dir]);
            e.ter.push_back(L.terrain() ? 1 : 0);
            e.pc.push_back((uint32_t)piece[o.s(i, j) + k]);
            const uint32_t lk = o.s(i, j) + k;
            for (uint32_t x = o.d.swimStart[lk]; x < o.d.swimStart[lk + 1]; ++x)
                if (o.d.swims[x].dir == dir && o.d.swims[x].gap == 1 && o.d.swims[x].kb < o.d.count(bc))
                    e.sbt.push_back(o.d.levels[o.d.start[bc] + o.d.swims[x].kb].t);
            e.sstart.push_back((uint32_t)e.sbt.size());
        }
        e.start.push_back((uint32_t)e.t.size());
        for (uint32_t k = o.d.start[bc]; k < o.d.start[bc + 1]; ++k)
            e.bt.push_back(o.d.levels[k].t);
        e.bstart.push_back((uint32_t)e.bt.size());
    }
}

// ngswim: the swim partners of level k of own cell (i, j) in direction dir: f(level, gap) with the partner a level of
// the cell gap cells away (which may lie in the border ring, or beyond it: then left out)
template <class F>
static void forSwims(const OwnView& o, int i, int j, uint32_t k, int dir, F&& f)
{
    const uint32_t lk = o.s(i, j) + k;
    for (uint32_t x = o.d.swimStart[lk]; x < o.d.swimStart[lk + 1]; ++x)
    {
        const DSwim& sw = o.d.swims[x];
        if (sw.dir != dir)
            continue;
        const int ni = i + dirX(dir) * sw.gap, nj = j + dirZ(dir) * sw.gap;
        if (ni < -o.b || nj < -o.b || ni >= TILE_CELLS + o.b || nj >= TILE_CELLS + o.b)
            continue;
        if (sw.kb < o.d.count(o.cidx(ni, nj)))
            f((int)sw.kb, (int)sw.gap);
    }
}

struct Stats
{
    long tiles = 0, blocks[4] = {}, levels = 0, pieces = 0, adj = 0, offLinks = 0, offMissing = 0, listBytes = 0;
    long fileBytes = 0, cellBytes = 0, pieceBytes = 0, adjBytes = 0, compBytes = 0, offBytes = 0, entryBytes = 0;
    long derived = 0, modelLevels = 0, coarse = 0, coarseBytes = 0;
    long xAgree = 0, xMineOnly = 0, xTheirsOnly = 0, xNoLevel = 0;
    long swimPairs = 0, swimRuns = 0, xSwimAgree = 0, xSwimMiss = 0, swimCoarse = 0, swimBytes = 0, swimGapPairs = 0, swimEdgeGaps = 0;
    long verifySwims = 0, verifySwimErrors = 0;
    long verifyLevels = 0, verifyErrors = 0, verifyPieces = 0, verifyPieceErrors = 0, verifyPortals = 0, verifyPortalErrors = 0;
    double maxHeightErr = 0;
    void add(const Stats& s)
    {
        tiles += s.tiles;
        for (int k = 0; k < 4; ++k)
            blocks[k] += s.blocks[k];
        levels += s.levels; pieces += s.pieces; adj += s.adj; offLinks += s.offLinks; offMissing += s.offMissing;
        listBytes += s.listBytes; fileBytes += s.fileBytes; cellBytes += s.cellBytes; pieceBytes += s.pieceBytes;
        adjBytes += s.adjBytes; compBytes += s.compBytes; offBytes += s.offBytes; entryBytes += s.entryBytes;
        derived += s.derived; modelLevels += s.modelLevels;
        xAgree += s.xAgree; xMineOnly += s.xMineOnly; xTheirsOnly += s.xTheirsOnly; xNoLevel += s.xNoLevel;
        swimPairs += s.swimPairs; swimRuns += s.swimRuns; xSwimAgree += s.xSwimAgree; xSwimMiss += s.xSwimMiss;
        swimCoarse += s.swimCoarse; verifySwims += s.verifySwims; verifySwimErrors += s.verifySwimErrors;
        swimGapPairs += s.swimGapPairs; swimEdgeGaps += s.swimEdgeGaps;
        verifyLevels += s.verifyLevels; verifyErrors += s.verifyErrors; verifyPieces += s.verifyPieces;
        verifyPieceErrors += s.verifyPieceErrors; verifyPortals += s.verifyPortals; verifyPortalErrors += s.verifyPortalErrors;
        maxHeightErr = std::max(maxHeightErr, s.maxHeightErr);
    }
};

static void encodeHeights(const OwnView& o, const Dump& d, int i0, int j0, const std::vector<int>& cs, const std::vector<uint8_t>& west,
                          const std::vector<uint8_t>& south, const std::vector<uint8_t>& derived, float hbase, std::vector<uint8_t>& out)
{
    DecBlock db;
    const int n = cs[BLOCK * BLOCK];
    for (int c = 0; c <= BLOCK * BLOCK; ++c)
        db.cellStart[c] = (uint16_t)cs[c];
    db.t.assign(n, NAN);
    db.west.resize(n);
    db.south.resize(n);
    db.derived.resize(n);
    db.hbase = hbase;
    std::vector<float> truth(n);
    for (int c = 0; c < BLOCK * BLOCK; ++c)
        for (int k = 0; k < cs[c + 1] - cs[c]; ++k)
        {
            const uint32_t lk = o.s(i0 + (c & 15), j0 + (c >> 4)) + k;
            db.west[cs[c] + k] = west[lk];
            db.south[cs[c] + k] = south[lk];
            db.derived[cs[c] + k] = derived[lk];
            truth[cs[c] + k] = d.levels[lk].t;
        }
    codeHeights<true>(db, truth.data(), &out);
}

// an off-mesh endpoint matched to a level
struct OffEnd
{
    bool ok = false;
    int GX = 0, GZ = 0, k = 0, tix = 0, tiz = 0;
    uint32_t piece = 0;
    float dist = 1e9f;
};
struct OffLine
{
    float a[3], b[3], r;
    bool both;
    OffEnd ea, eb;
};

struct TileWork
{
    std::vector<uint8_t> group;           // per piece
    std::vector<uint16_t> rx0, rz0, rx1, rz1;  // per piece, its rectangle
    std::vector<uint16_t> coarse;         // per piece, its coarse node
    std::vector<CoarseRec> crec;
    uint32_t nCoarse = 0;
    std::vector<std::pair<uint32_t, AdjRec>> adj;  // links of this tile's pieces (piece, link)
    uint32_t nPieces = 0;
};

static void putVec(FILE* f, const void* p, size_t n) { if (n) fwrite(p, 1, n, f); }

struct Encoder
{
    std::string mapsDir, outDir, workDir, name;
    int map = 0;
    bool verify = true;
    std::mutex mu;
    std::map<std::pair<int, int>, EdgeInfo> edges;
    std::map<std::pair<int, int>, TileWork> work;
    std::vector<OffLine> offs;
    // spawn exits: (tile, from cell and level, to cell and level), resolved in pass A
    struct Exit { int tix, tiz, aGX, aGZ, ak, bGX, bGZ, bk; uint32_t pa, pb; };
    std::vector<Exit> exits;
    Stats total;
    // links across a tile edge that the two tiles' grids do not agree on (dropped), for the border report:
    // kind 0 the neighbour tile does not exist, 1 my link's ring level is not among the neighbour's own levels, 2 the
    // neighbour's level does not link back, 3 the neighbour's link's ring level is not among my levels, 4 my level does
    // not link back to the neighbour's link
    struct Border { int tix, tiz, kind, side, i, j; float t, tb; int ter; };
    std::vector<Border> borders;
    // per tile, the roots of its islands that cross a tile edge and leave the grid (crossTileIslands)
    std::map<std::pair<int, int>, std::vector<uint32_t>> islandsAcross;
    const std::vector<uint32_t>* acrossOf(int tix, int tiz) const
    {
        auto it = islandsAcross.find({ tix, tiz });
        return it == islandsAcross.end() ? nullptr : &it->second;
    }

    static int GXof(int tix, int i) { return (tix + 32) * TILE_CELLS + i; }

    // pass A: pieces, edge lines, off-mesh endpoints, spawn exits
    void passA(const TileId& id)
    {
        Dump d;
        if (!d.read(id.path))
            return;
        dropIslands(d, id.tix, id.tiz, acrossOf(id.tix, id.tiz), true);
        prepareStage(d);
        OwnView o(d);
        std::vector<int32_t> piece;
        std::vector<TPieceRect> rects;
        tilePieces(o, gCap, piece, rects);
        EdgeInfo e;
        e.have = true;
        edgeLine(o, piece, true, e.east);
        edgeLine(o, piece, false, e.north);
        TileWork tw;
        tw.nPieces = (uint32_t)rects.size();
        for (const TPieceRect& r : rects)
        {
            tw.group.push_back(r.group);
            tw.rx0.push_back((uint16_t)r.x0);
            tw.rz0.push_back((uint16_t)r.z0);
            tw.rx1.push_back((uint16_t)r.x1);
            tw.rz1.push_back((uint16_t)r.z1);
        }
        // off-mesh endpoints inside this tile: the nearest level within the link's radius across and 2 yd up and down
        std::vector<std::pair<size_t, int>> found;
        std::vector<OffEnd> res;
        for (size_t li = 0; li < offs.size(); ++li)
            for (int end = 0; end < 2; ++end)
            {
                const float* p = end == 0 ? offs[li].a : offs[li].b;
                const double X = p[1] / CELL, Z = p[0] / CELL;  // tile-relative later
                const int gx = (int)floor(X) + 64000, gz = (int)floor(Z) + 64000;
                const int ti = gx / TILE_CELLS - 32, tj = gz / TILE_CELLS - 32;
                if (ti != id.tix || tj != id.tiz)
                    continue;
                OffEnd best;
                const int R = (int)ceil(offs[li].r / CELL);
                for (int dz = -R; dz <= R; ++dz)
                    for (int dx = -R; dx <= R; ++dx)
                    {
                        const int i = gx % TILE_CELLS + dx, j = gz % TILE_CELLS + dz;
                        if (i < 0 || j < 0 || i >= TILE_CELLS || j >= TILE_CELLS)
                            continue;
                        const double cx = (i + 0.5) + (double)(id.tix + 32) * TILE_CELLS - 64000, cz = (j + 0.5) + (double)(id.tiz + 32) * TILE_CELLS - 64000;
                        const float across = (float)(hypot(cx - X, cz - Z) * CELL);
                        if (across > offs[li].r)
                            continue;
                        for (uint32_t k = 0; k < o.n(i, j); ++k)
                        {
                            const float dzv = o.L(i, j, k).t - p[2];
                            if (fabsf(dzv) > 2.0f)
                                continue;
                            const float dist = sqrtf(across * across + dzv * dzv);
                            if (dist < best.dist)
                            {
                                best.ok = true;
                                best.dist = dist;
                                best.GX = GXof(id.tix, i);
                                best.GZ = GXof(id.tiz, j);
                                best.k = (int)k;
                                best.tix = id.tix;
                                best.tiz = id.tiz;
                                best.piece = (uint32_t)piece[o.s(i, j) + k];
                            }
                        }
                    }
                if (best.ok)
                {
                    found.push_back({ li, end });
                    res.push_back(best);
                }
            }
        // spawn exits (one way, from a spawn area into the play area); cells in the dump's coordinates
        std::vector<Exit> ex;
        for (const DExit& x : d.exits)
        {
            auto lvl = [&](int cell, float s, int& i, int& j, int& k) {
                i = cell % d.w - d.border;
                j = cell / d.w - d.border;
                k = -1;
                if (i < 0 || j < 0 || i >= TILE_CELLS || j >= TILE_CELLS)
                    return;
                float bd = 0.6f;
                for (uint32_t q = 0; q < o.n(i, j); ++q)
                    if (fabsf(o.L(i, j, q).t - s) < bd)
                    {
                        bd = fabsf(o.L(i, j, q).t - s);
                        k = (int)q;
                    }
            };
            int ai, aj, ak, bi, bj, bk;
            lvl(x.cellA, x.sA, ai, aj, ak);
            lvl(x.cellB, x.sB, bi, bj, bk);
            if (ak < 0 || bk < 0)
                continue;
            ex.push_back({ id.tix, id.tiz, GXof(id.tix, ai), GXof(id.tiz, aj), ak, GXof(id.tix, bi), GXof(id.tiz, bj), bk,
                           (uint32_t)piece[o.s(ai, aj) + ak], (uint32_t)piece[o.s(bi, bj) + bk] });
        }
        std::lock_guard<std::mutex> g(mu);
        edges[{ id.tix, id.tiz }] = std::move(e);
        work[{ id.tix, id.tiz }] = std::move(tw);
        for (size_t q = 0; q < found.size(); ++q)
        {
            OffEnd& t = found[q].second == 0 ? offs[found[q].first].ea : offs[found[q].first].eb;
            if (!t.ok || res[q].dist < t.dist)
                t = res[q];
        }
        exits.insert(exits.end(), ex.begin(), ex.end());
    }

    uint8_t groupOfPiece(int tix, int tiz, uint32_t p)
    {
        auto it = work.find({ tix, tiz });
        return it == work.end() || p >= it->second.group.size() ? 0 : it->second.group[p];
    }

    // pass B: cells, piece lists, portals; writes OUTDIR/tmp/TILE (entries, blob, lists, rects) and keeps the links
    void passB(const TileId& id, MapTerrain& terr)
    {
        Dump d;
        if (!d.read(id.path))
            return;
        dropIslands(d, id.tix, id.tiz, acrossOf(id.tix, id.tiz), false);
        prepareStage(d);
        OwnView o(d);
        Stats st;
        st.tiles = 1;
        std::vector<int32_t> piece;
        std::vector<TPieceRect> rects;
        tilePieces(o, gCap, piece, rects);
        const EdgeInfo* W = nullptr;
        const EdgeInfo* S = nullptr;
        {
            std::lock_guard<std::mutex> g(mu);
            auto it = edges.find({ id.tix - 1, id.tiz });
            if (it != edges.end() && it->second.have)
                W = &it->second;
            it = edges.find({ id.tix, id.tiz - 1 });
            if (it != edges.end() && it->second.have)
                S = &it->second;
        }
        std::vector<uint8_t> derived(d.levels.size(), 0);
        double hsum = 0;
        long hn = 0;
        for (int j = 0; j < TILE_CELLS; ++j)
            for (int i = 0; i < TILE_CELLS; ++i)
            {
                const uint32_t s0 = o.s(i, j), n = o.n(i, j);
                st.levels += n;
                const float wy = (float)((id.tix * TILE_CELLS + i + 0.5) * CELL), wx = (float)((id.tiz * TILE_CELLS + j + 0.5) * CELL);
                for (uint32_t k = 0; k < n; ++k)
                {
                    const DLevel& L = d.levels[s0 + k];
                    st.modelLevels += !L.terrain();
                    float h;
                    if (L.terrain() && terr.height(wx, wy, h) && fabsf(L.t - h) <= DERIVE_TOL)
                    {
                        derived[s0 + k] = 1;
                        st.derived++;
                    }
                    else
                    {
                        hsum += L.t;
                        ++hn;
                    }
                }
            }
        const float hbase = hn ? roundf((float)(hsum / hn) * HQ) / HQ : 0.0f;
        // west and south partners; across the tile's edges the agreed links, with the neighbour's piece
        std::vector<uint8_t> west(d.levels.size(), 0xff), south(d.levels.size(), 0xff);
        struct XRec { uint32_t mine, theirs; int side, along; };
        std::vector<XRec> xrecs;
        std::vector<Border> xb;
        // the neighbours' links into this tile that this tile does not take (the other half of the agreement check),
        // and links out of the east and north edges into a tile that does not exist
        for (int side = 0; side < 2; ++side)
        {
            const EdgeInfo* N = side == 0 ? W : S;
            if (!N)
                continue;
            const EdgeLine& e = side == 0 ? N->east : N->north;
            for (int q = 0; q < TILE_CELLS; ++q)
            {
                const int i = side == 0 ? 0 : q, j = side == 0 ? q : 0;
                for (uint32_t m = e.start[q]; m < e.start[q + 1]; ++m)
                {
                    if (e.con[m] == 0xff)
                        continue;
                    const float tb = e.bt[e.bstart[q] + e.con[m]];
                    int best = -1;
                    float bd = LINK_TOL;
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                        if (fabsf(o.L(i, j, k).t - tb) <= bd)
                        {
                            bd = fabsf(o.L(i, j, k).t - tb);
                            best = (int)k;
                        }
                    if (best < 0)
                    {
                        st.xTheirsOnly++;
                        xb.push_back({ id.tix, id.tiz, 3, side == 0 ? 0 : 3, i, j, tb, e.t[m], e.ter[m] });
                        continue;
                    }
                    const DLevel& L = o.L(i, j, best);
                    const int dir = side == 0 ? 0 : 3;
                    const int bci = side == 0 ? -1 : i, bcj = side == 0 ? j : -1;
                    if (L.con[dir] == 0xff || fabsf(d.levels[d.start[(bci + o.b) + (bcj + o.b) * d.w] + L.con[dir]].t - e.t[m]) > LINK_TOL)
                    {
                        st.xTheirsOnly++;
                        xb.push_back({ id.tix, id.tiz, 4, side == 0 ? 0 : 3, i, j, L.t, e.t[m], L.terrain() ? 1 : 0 });
                    }
                }
            }
        }
        {
            bool haveE, haveN;
            {
                std::lock_guard<std::mutex> g(mu);
                haveE = edges.count({ id.tix + 1, id.tiz }) != 0;
                haveN = edges.count({ id.tix, id.tiz + 1 }) != 0;
            }
            for (int q = 0; q < TILE_CELLS; ++q)
                for (int side = 0; side < 2; ++side)
                {
                    if (side == 0 ? haveE : haveN)
                        continue;
                    const int i = side == 0 ? TILE_CELLS - 1 : q, j = side == 0 ? q : TILE_CELLS - 1, dir = side == 0 ? 2 : 1;
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                        if (o.L(i, j, k).con[dir] != 0xff)
                        {
                            const int bci = side == 0 ? i + 1 : i, bcj = side == 0 ? j : j + 1;
                            st.xNoLevel++;
                            xb.push_back({ id.tix, id.tiz, 0, dir, i, j, o.L(i, j, k).t,
                                           d.levels[d.start[(bci + o.b) + (bcj + o.b) * d.w] + o.L(i, j, k).con[dir]].t,
                                           o.L(i, j, k).terrain() ? 1 : 0 });
                        }
                }
        }
        for (int j = 0; j < TILE_CELLS; ++j)
            for (int i = 0; i < TILE_CELLS; ++i)
                for (uint32_t k = 0; k < o.n(i, j); ++k)
                {
                    const uint32_t lk = o.s(i, j) + k;
                    const DLevel& L = d.levels[lk];
                    for (int side = 0; side < 2; ++side)
                    {
                        const int dir = side == 0 ? 0 : 3;
                        const bool edge = side == 0 ? i == 0 : j == 0;
                        uint8_t& out = side == 0 ? west[lk] : south[lk];
                        if (!edge)
                        {
                            out = L.con[dir];
                            continue;
                        }
                        if (L.con[dir] == 0xff)
                            continue;
                        const EdgeInfo* N = side == 0 ? W : S;
                        const int bci = side == 0 ? -1 : i, bcj = side == 0 ? j : -1;
                        const float tring = d.levels[d.start[(bci + o.b) + (bcj + o.b) * d.w] + L.con[dir]].t;
                        if (!N)
                        {
                            st.xNoLevel++;
                            xb.push_back({ id.tix, id.tiz, 0, side == 0 ? 0 : 3, i, j, L.t, tring, L.terrain() ? 1 : 0 });
                            continue;
                        }
                        const int q = side == 0 ? j : i;
                        const int bi = side == 0 ? -1 : i, bj = side == 0 ? j : -1;
                        const int bc = (bi + o.b) + (bj + o.b) * d.w;
                        const float tb = d.levels[d.start[bc] + L.con[dir]].t;
                        const EdgeLine& e = side == 0 ? N->east : N->north;
                        int best = -1;
                        float bd = LINK_TOL;
                        for (uint32_t m = e.start[q]; m < e.start[q + 1]; ++m)
                            if (fabsf(e.t[m] - tb) <= bd)
                            {
                                bd = fabsf(e.t[m] - tb);
                                best = (int)(m - e.start[q]);
                            }
                        if (best < 0)
                        {
                            st.xNoLevel++;
                            xb.push_back({ id.tix, id.tiz, 1, side == 0 ? 0 : 3, i, j, L.t, tb, L.terrain() ? 1 : 0 });
                            continue;
                        }
                        const uint8_t back = e.con[e.start[q] + best];
                        if (back == 0xff || fabsf(e.bt[e.bstart[q] + back] - L.t) > LINK_TOL)
                        {
                            st.xMineOnly++;
                            xb.push_back({ id.tix, id.tiz, 2, side == 0 ? 0 : 3, i, j, L.t, tb, L.terrain() ? 1 : 0 });
                            continue;
                        }
                        out = (uint8_t)best;
                        st.xAgree++;
                        xrecs.push_back({ (uint32_t)piece[lk], e.pc[e.start[q] + best], side, q });
                    }
                }
        // links of the pieces: runs of linked pairs along a shared side
        std::vector<std::pair<uint32_t, AdjRec>> own;
        std::vector<std::pair<uint32_t, AdjRec>> foreignW, foreignS;
        {
            struct Rec { uint32_t a, b; int orient, line, along; };
            std::vector<Rec> recs;
            for (int j = 0; j < TILE_CELLS; ++j)
                for (int i = 0; i < TILE_CELLS; ++i)
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                    {
                        const DLevel& L = o.L(i, j, k);
                        const uint32_t a = (uint32_t)piece[o.s(i, j) + k];
                        if (i + 1 < TILE_CELLS && L.con[2] != 0xff)
                        {
                            const uint32_t b = (uint32_t)piece[o.s(i + 1, j) + L.con[2]];
                            if (b != a)
                                recs.push_back({ a, b, 0, i + 1, j });
                        }
                        if (j + 1 < TILE_CELLS && L.con[1] != 0xff)
                        {
                            const uint32_t b = (uint32_t)piece[o.s(i, j + 1) + L.con[1]];
                            if (b != a)
                                recs.push_back({ a, b, 1, j + 1, i });
                        }
                    }
            std::sort(recs.begin(), recs.end(), [](const Rec& x, const Rec& y) {
                return std::tie(x.a, x.b, x.orient, x.line, x.along) < std::tie(y.a, y.b, y.orient, y.line, y.along);
            });
            for (size_t r = 0; r < recs.size();)
            {
                size_t e = r + 1;
                while (e < recs.size() && recs[e].a == recs[r].a && recs[e].b == recs[r].b && recs[e].orient == recs[r].orient &&
                       recs[e].line == recs[r].line && recs[e].along == recs[e - 1].along + 1)
                    ++e;
                const Rec& R = recs[r];
                const int lo = R.along, hi = recs[e - 1].along;
                // a lies west (south) of the line, b east (north)
                own.push_back({ R.a, AdjRec::make(R.b, 0, R.orient == 0 ? 2 : 1, 0, lo, hi, rects[R.b].group) });
                own.push_back({ R.b, AdjRec::make(R.a, 0, R.orient == 0 ? 0 : 3, 0, lo, hi, rects[R.a].group) });
                r = e;
            }
            std::sort(xrecs.begin(), xrecs.end(), [](const XRec& x, const XRec& y) {
                return std::tie(x.side, x.mine, x.theirs, x.along) < std::tie(y.side, y.mine, y.theirs, y.along);
            });
            for (size_t r = 0; r < xrecs.size();)
            {
                size_t e = r + 1;
                while (e < xrecs.size() && xrecs[e].side == xrecs[r].side && xrecs[e].mine == xrecs[r].mine && xrecs[e].theirs == xrecs[r].theirs &&
                       xrecs[e].along == xrecs[e - 1].along + 1)
                    ++e;
                const XRec& R = xrecs[r];
                const int lo = R.along, hi = xrecs[e - 1].along;
                const int ntix = R.side == 0 ? id.tix - 1 : id.tix, ntiz = R.side == 0 ? id.tiz : id.tiz - 1;
                uint8_t ng;
                {
                    std::lock_guard<std::mutex> g(mu);
                    ng = groupOfPiece(ntix, ntiz, R.theirs);
                }
                if (R.side == 0)
                {
                    own.push_back({ R.mine, AdjRec::make(R.theirs, 1, 0, 0, lo, hi, ng) });
                    foreignW.push_back({ R.theirs, AdjRec::make(R.mine, 2, 2, 0, lo, hi, rects[R.mine].group) });
                }
                else
                {
                    own.push_back({ R.mine, AdjRec::make(R.theirs, 3, 3, 0, lo, hi, ng) });
                    foreignS.push_back({ R.theirs, AdjRec::make(R.mine, 4, 1, 0, lo, hi, rects[R.mine].group) });
                }
                r = e;
            }
        }
        // ngswim: the swim runs, runs of swim-linked level pairs along a shared side between two pieces, inside the tile
        // and across its west and south edges where both tiles' grids agree on the pair (as for the walk links)
        {
            // a lies west (south) of b, gap cells apart; line is the boundary east (north) of a's cell
            struct Rec { uint32_t a, b; int orient, gap, line, along; };
            std::vector<Rec> recs;
            for (int j = 0; j < TILE_CELLS; ++j)
                for (int i = 0; i < TILE_CELLS; ++i)
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                    {
                        const uint32_t a = (uint32_t)piece[o.s(i, j) + k];
                        for (int dir : { 2, 1 })
                            forSwims(o, i, j, k, dir, [&](int kb, int gap) {
                                const int ni = i + dirX(dir) * gap, nj = j + dirZ(dir) * gap;
                                if (ni >= TILE_CELLS || nj >= TILE_CELLS)
                                {
                                    // across the tile's edge: only the neighbour cell's pairs are agreed between the tiles
                                    if (gap > 1)
                                        st.swimEdgeGaps++;
                                    return;
                                }
                                const uint32_t b = (uint32_t)piece[o.s(ni, nj) + kb];
                                st.swimPairs++;
                                st.swimGapPairs += gap > 1;
                                if (b != a)
                                    recs.push_back({ a, b, dir == 2 ? 0 : 1, gap, dir == 2 ? i + 1 : j + 1, dir == 2 ? j : i });
                            });
                    }
            std::sort(recs.begin(), recs.end(), [](const Rec& x, const Rec& y) {
                return std::tie(x.a, x.b, x.orient, x.gap, x.line, x.along) < std::tie(y.a, y.b, y.orient, y.gap, y.line, y.along);
            });
            for (size_t r = 0; r < recs.size();)
            {
                size_t e = r + 1;
                while (e < recs.size() && recs[e].a == recs[r].a && recs[e].b == recs[r].b && recs[e].orient == recs[r].orient &&
                       recs[e].gap == recs[r].gap && recs[e].line == recs[r].line && recs[e].along == recs[e - 1].along + 1 &&
                       recs[e].along - recs[r].along <= 255)
                    ++e;
                const Rec& R = recs[r];
                const int lo = R.along, hi = recs[e - 1].along;
                // b's side: the boundary west (south) of b's cell, gap - 1 lines further
                own.push_back({ R.a, AdjRec::makeSwim(R.b, 0, R.orient == 0 ? 2 : 1, R.line, lo, hi, R.gap) });
                own.push_back({ R.b, AdjRec::makeSwim(R.a, 0, R.orient == 0 ? 0 : 3, R.line + R.gap - 1, lo, hi, R.gap) });
                st.swimRuns += 2;
                r = e;
            }
            std::vector<XRec> xs;
            for (int side = 0; side < 2; ++side)
            {
                const EdgeInfo* N = side == 0 ? W : S;
                const int dir = side == 0 ? 0 : 3;
                for (int q = 0; q < TILE_CELLS; ++q)
                {
                    const int i = side == 0 ? 0 : q, j = side == 0 ? q : 0;
                    const int bi = side == 0 ? -1 : i, bj = side == 0 ? j : -1;
                    const uint32_t bs = d.start[o.cidx(bi, bj)];
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                    {
                        const float tk = o.L(i, j, k).t;
                        forSwims(o, i, j, k, dir, [&](int kb, int gap) {
                            if (gap > 1)
                                return;  // counted from the other tile (st.swimEdgeGaps)
                            if (!N)
                            {
                                st.xSwimMiss++;
                                return;
                            }
                            const EdgeLine& e = side == 0 ? N->east : N->north;
                            const float tb = d.levels[bs + kb].t;
                            int best = -1;
                            float bd = LINK_TOL;
                            for (uint32_t m = e.start[q]; m < e.start[q + 1]; ++m)
                                if (fabsf(e.t[m] - tb) <= bd)
                                {
                                    bd = fabsf(e.t[m] - tb);
                                    best = (int)m;
                                }
                            bool back = false;
                            if (best >= 0)
                                for (uint32_t x = e.sstart[best]; x < e.sstart[best + 1] && !back; ++x)
                                    back = fabsf(e.sbt[x] - tk) <= LINK_TOL;
                            if (!back)
                            {
                                st.xSwimMiss++;
                                return;
                            }
                            st.xSwimAgree++;
                            xs.push_back({ (uint32_t)piece[o.s(i, j) + k], e.pc[best], side, q });
                        });
                    }
                }
            }
            std::sort(xs.begin(), xs.end(), [](const XRec& x, const XRec& y) {
                return std::tie(x.side, x.mine, x.theirs, x.along) < std::tie(y.side, y.mine, y.theirs, y.along);
            });
            for (size_t r = 0; r < xs.size();)
            {
                size_t e = r + 1;
                while (e < xs.size() && xs[e].side == xs[r].side && xs[e].mine == xs[r].mine && xs[e].theirs == xs[r].theirs &&
                       xs[e].along == xs[e - 1].along + 1 && xs[e].along - xs[r].along <= 255)
                    ++e;
                const XRec& R = xs[r];
                const int lo = R.along, hi = xs[e - 1].along;
                // the line is 0 on this tile's side and TILE_CELLS on the neighbour's
                if (R.side == 0)
                {
                    own.push_back({ R.mine, AdjRec::makeSwim(R.theirs, 1, 0, 0, lo, hi, 1) });
                    foreignW.push_back({ R.theirs, AdjRec::makeSwim(R.mine, 2, 2, TILE_CELLS, lo, hi, 1) });
                }
                else
                {
                    own.push_back({ R.mine, AdjRec::makeSwim(R.theirs, 3, 3, 0, lo, hi, 1) });
                    foreignS.push_back({ R.theirs, AdjRec::makeSwim(R.mine, 4, 1, TILE_CELLS, lo, hi, 1) });
                }
                st.swimRuns += 2;
                r = e;
            }
        }
        // blocks
        const bool u16 = rects.size() < 65536;
        std::vector<BlockEntry> entries(NBLOCKS);
        std::vector<uint8_t> blob, lists;
        std::vector<int> cs(BLOCK * BLOCK + 1);
        for (int bz = 0; bz < BLOCKS; ++bz)
            for (int bx = 0; bx < BLOCKS; ++bx)
            {
                const int bi = bx + bz * BLOCKS;
                const int i0 = bx * BLOCK, j0 = bz * BLOCK;
                cs[0] = 0;
                for (int c = 0; c < BLOCK * BLOCK; ++c)
                    cs[c + 1] = cs[c] + (int)o.n(i0 + (c & 15), j0 + (c >> 4));
                const int nl = cs[BLOCK * BLOCK];
                BlockEntry& be = entries[bi];
                be.ref = 0;
                if (nl == 0)
                {
                    be.w = BT_EMPTY;
                    st.blocks[0]++;
                    continue;
                }
                // the block's pieces, in order of first appearance
                std::vector<uint32_t> plist;
                bool single = nl == BLOCK * BLOCK, inside = true, allDer = true;
                int area0 = -1;
                bool oneArea = true;
                for (int c = 0; c < BLOCK * BLOCK; ++c)
                {
                    const int i = i0 + (c & 15), j = j0 + (c >> 4);
                    if (o.n(i, j) != 1)
                        single = false;
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                    {
                        const uint32_t lk = o.s(i, j) + k;
                        const uint32_t p = (uint32_t)piece[lk];
                        if (std::find(plist.begin(), plist.end(), p) == plist.end())
                            plist.push_back(p);
                        if ((c & 15) > 0 && west[lk] != 0)
                            inside = false;
                        if ((c >> 4) > 0 && south[lk] != 0)
                            inside = false;
                        if (!derived[lk])
                            allDer = false;
                        const int a = storedArea(d.levels[lk]);
                        if (area0 < 0)
                            area0 = a;
                        else if (a != area0)
                            oneArea = false;
                    }
                }
                if (plist.size() == 1)
                    be.ref = plist[0];
                else
                {
                    be.ref = 0x80000000u | (uint32_t)lists.size();
                    const uint16_t cnt = (uint16_t)plist.size();
                    lists.push_back((uint8_t)cnt);
                    lists.push_back((uint8_t)(cnt >> 8));
                    for (uint32_t p : plist)
                    {
                        if (u16)
                        {
                            lists.push_back((uint8_t)p);
                            lists.push_back((uint8_t)(p >> 8));
                        }
                        else
                            for (int q = 0; q < 4; ++q)
                                lists.push_back((uint8_t)(p >> (8 * q)));
                    }
                }
                const bool full = single && inside;
                if (full)
                {
                    const bool uniform = allDer && oneArea;
                    bool simple[2];
                    for (int side = 0; side < 2; ++side)
                    {
                        simple[side] = true;
                        for (int q = 0; q < BLOCK && simple[side]; ++q)
                        {
                            const int c = side == 0 ? q * BLOCK : q;
                            const uint32_t lk = o.s(i0 + (c & 15), j0 + (c >> 4));
                            if ((side == 0 ? west[lk] : south[lk]) != 0)
                                simple[side] = false;
                        }
                    }
                    uint32_t off = 0;
                    if (!simple[0] || !simple[1] || !uniform)
                    {
                        while (blob.size() & 3)
                            blob.push_back(0);
                        off = (uint32_t)blob.size();
                        if (!uniform)
                            for (int q = 0; q < 4; ++q)
                                blob.push_back(0);
                        for (int side = 0; side < 2; ++side)
                        {
                            if (simple[side])
                                continue;
                            for (int q = 0; q < BLOCK; ++q)
                            {
                                const int c = side == 0 ? q * BLOCK : q;
                                const uint32_t lk = o.s(i0 + (c & 15), j0 + (c >> 4));
                                blob.push_back(side == 0 ? west[lk] : south[lk]);
                            }
                        }
                        if (!uniform)
                        {
                            while (blob.size() & 3)
                                blob.push_back(0);
                            const uint16_t bodyOff = (uint16_t)(blob.size() - off);
                            memcpy(&blob[off], &bodyOff, 2);
                            std::vector<uint8_t> pal;
                            bool anyDer = false, anyExp = false;
                            for (int c = 0; c < BLOCK * BLOCK; ++c)
                            {
                                const uint32_t lk = o.s(i0 + (c & 15), j0 + (c >> 4));
                                const uint8_t a = storedArea(d.levels[lk]);
                                if (std::find(pal.begin(), pal.end(), a) == pal.end())
                                    pal.push_back(a);
                                (derived[lk] ? anyDer : anyExp) = true;
                            }
                            std::sort(pal.begin(), pal.end());
                            const uint8_t flags = (anyDer ? GF_ANY_DERIVED : 0) | (anyExp ? GF_ANY_EXPLICIT : 0);
                            blob.push_back((uint8_t)pal.size());
                            blob.push_back(flags);
                            blob.push_back(0);
                            blob.push_back(0);
                            blob.insert(blob.end(), pal.begin(), pal.end());
                            BitWriter aw;
                            const int bP = bitsFor((int)pal.size());
                            for (int c = 0; c < BLOCK * BLOCK; ++c)
                            {
                                const uint32_t lk = o.s(i0 + (c & 15), j0 + (c >> 4));
                                aw.put((uint32_t)(std::find(pal.begin(), pal.end(), storedArea(d.levels[lk])) - pal.begin()), bP);
                            }
                            aw.flush();
                            aw.out.resize((BLOCK * BLOCK * bP + 7) / 8);
                            blob.insert(blob.end(), aw.out.begin(), aw.out.end());
                            if (anyDer && anyExp)
                            {
                                uint8_t db[32] = {};
                                for (int c = 0; c < BLOCK * BLOCK; ++c)
                                    if (derived[o.s(i0 + (c & 15), j0 + (c >> 4))])
                                        db[c >> 3] |= (uint8_t)(1 << (c & 7));
                                blob.insert(blob.end(), db, db + 32);
                            }
                            encodeHeights(o, d, i0, j0, cs, west, south, derived, hbase, blob);
                        }
                    }
                    if ((off >> 2) >= (1u << 24))
                    {
                        fprintf(stderr, "blob too large for uniform offsets\n");
                        exit(1);
                    }
                    st.blocks[uniform ? 1 : 3]++;
                    be.w = (uniform ? BT_UNIFORM : BT_SHEET) | ((uint32_t)(uniform ? area0 : 0) << 2) | (simple[0] ? 64 : 0) |
                           (simple[1] ? 128 : 0) | ((off >> 2) << 8);
                    continue;
                }
                // general
                st.blocks[2]++;
                const size_t b0 = blob.size();
                std::vector<uint8_t> pal;
                bool anyDer = false, anyExp = false;
                for (int c = 0; c < BLOCK * BLOCK; ++c)
                {
                    const int i = i0 + (c & 15), j = j0 + (c >> 4);
                    for (uint32_t k = 0; k < o.n(i, j); ++k)
                    {
                        const uint32_t lk = o.s(i, j) + k;
                        const uint8_t a = storedArea(d.levels[lk]);
                        if (std::find(pal.begin(), pal.end(), a) == pal.end())
                            pal.push_back(a);
                        (derived[lk] ? anyDer : anyExp) = true;
                    }
                }
                std::sort(pal.begin(), pal.end());
                std::vector<uint8_t> esc, counts;
                int cmode = 0;
                for (cmode = 0; cmode < 3; ++cmode)
                {
                    const int bits = 2 << cmode, maxc = (1 << bits) - 1;
                    counts.assign(BLOCK * BLOCK * bits / 8, 0);
                    esc.clear();
                    for (int c = 0; c < BLOCK * BLOCK; ++c)
                    {
                        const int n = cs[c + 1] - cs[c];
                        const int code = n < maxc ? n : maxc;
                        const int bit = c * bits;
                        counts[bit >> 3] |= (uint8_t)(code << (bit & 7));
                        if (code == maxc)
                            esc.push_back((uint8_t)n);
                    }
                    if (esc.size() <= 255)
                        break;
                }
                if (cmode == 3 || plist.size() > 65535)
                {
                    fprintf(stderr, "block too complex (escapes or pieces)\n");
                    exit(1);
                }
                const int bPc = bitsFor((int)plist.size());
                const uint8_t flags = (anyDer ? GF_ANY_DERIVED : 0) | (anyExp ? GF_ANY_EXPLICIT : 0) | (uint8_t)(cmode << 2);
                blob.push_back((uint8_t)pal.size());
                blob.push_back(flags);
                blob.push_back((uint8_t)esc.size());
                blob.push_back((uint8_t)bPc);
                blob.insert(blob.end(), pal.begin(), pal.end());
                blob.insert(blob.end(), counts.begin(), counts.end());
                blob.insert(blob.end(), esc.begin(), esc.end());
                BitWriter bw;
                const int bP = bitsFor((int)pal.size());
                const bool mixed = anyDer && anyExp;
                for (int c = 0; c < BLOCK * BLOCK; ++c)
                {
                    const int ci = c & 15, cj = c >> 4;
                    const int i = i0 + ci, j = j0 + cj;
                    const int ncell = cs[c + 1] - cs[c];
                    for (int k = 0; k < ncell; ++k)
                    {
                        const uint32_t lk = o.s(i, j) + k;
                        bw.put((uint32_t)(std::find(pal.begin(), pal.end(), storedArea(d.levels[lk])) - pal.begin()), bP);
                        if (ncell > 1)
                            bw.put((uint32_t)(std::find(plist.begin(), plist.end(), (uint32_t)piece[lk]) - plist.begin()), bPc);
                        if (mixed)
                            bw.put(derived[lk], 1);
                        for (int side = 0; side < 2; ++side)
                        {
                            const uint8_t v = side == 0 ? west[lk] : south[lk];
                            const bool inside2 = side == 0 ? ci > 0 : cj > 0;
                            if (inside2)
                            {
                                const int nc = side == 0 ? c - 1 : c - BLOCK;
                                const int nn = cs[nc + 1] - cs[nc];
                                bw.put(v == 0xff ? 0 : v + 1, bitsFor(nn + 1));
                            }
                            else if (v == 0xff)
                                bw.put(0, 2);
                            else if (v < 2)
                                bw.put(v + 1, 2);
                            else
                            {
                                bw.put(3, 2);
                                bw.put(v, 8);
                            }
                        }
                    }
                }
                bw.flush();
                if (bw.out.size() > 65535)
                {
                    fprintf(stderr, "bitstream too long\n");
                    exit(1);
                }
                const uint16_t bb = (uint16_t)bw.out.size();
                blob.push_back((uint8_t)bb);
                blob.push_back((uint8_t)(bb >> 8));
                blob.insert(blob.end(), bw.out.begin(), bw.out.end());
                encodeHeights(o, d, i0, j0, cs, west, south, derived, hbase, blob);
                if (b0 >= (1u << 30))
                {
                    fprintf(stderr, "blob too large\n");
                    exit(1);
                }
                be.w = BT_GENERAL | ((uint32_t)b0 << 2);
            }
        // write the tile's parts for pass C
        char name[256];
        snprintf(name, sizeof(name), "%s/%s_%02d_%02d.tmp", workDir.c_str(), this->name.c_str(), id.tix + 32, id.tiz + 32);
        FILE* f = fopen(name, "wb");
        const uint32_t hdr[6] = { (uint32_t)rects.size(), (uint32_t)blob.size(), (uint32_t)lists.size(), u16 ? 1u : 0u, 0, 0 };
        fwrite(hdr, sizeof(hdr), 1, f);
        fwrite(&hbase, 4, 1, f);
        fwrite(entries.data(), sizeof(BlockEntry), NBLOCKS, f);
        putVec(f, blob.data(), blob.size());
        putVec(f, lists.data(), lists.size());
        for (const TPieceRect& r : rects)
        {
            const int32_t v[5] = { r.x0, r.z0, r.x1, r.z1, r.group };
            fwrite(v, sizeof(v), 1, f);
        }
        fclose(f);
        st.cellBytes += NBLOCKS * sizeof(BlockEntry) + blob.size();
        st.listBytes += lists.size();
        std::lock_guard<std::mutex> g(mu);
        TileWork& tw = work[{ id.tix, id.tiz }];
        tw.adj.insert(tw.adj.end(), own.begin(), own.end());
        if (!foreignW.empty())
        {
            TileWork& n = work[{ id.tix - 1, id.tiz }];
            n.adj.insert(n.adj.end(), foreignW.begin(), foreignW.end());
        }
        if (!foreignS.empty())
        {
            TileWork& n = work[{ id.tix, id.tiz - 1 }];
            n.adj.insert(n.adj.end(), foreignS.begin(), foreignS.end());
        }
        total.add(st);
        borders.insert(borders.end(), xb.begin(), xb.end());
        printf("%03d %d,%d levels %ld pieces %zu blocks %ld/%ld/%ld/%ld cells %ld lists %zu cross %ld/%ld/%ld\n", map, id.tix, id.tiz,
               st.levels, rects.size(), st.blocks[0], st.blocks[1], st.blocks[3], st.blocks[2], st.cellBytes, lists.size(), st.xAgree,
               st.xMineOnly, st.xNoLevel);
        fflush(stdout);
    }
};

// the crc32 of a file (0 when it cannot be read)
static uint32_t fileCrc(const std::string& path)
{
    FILE* f = fopen(path.c_str(), "rb");
    if (!f)
        return 0;
    uLong crc = crc32(0L, Z_NULL, 0);
    std::vector<uint8_t> buf(1 << 20);
    size_t n;
    while ((n = fread(buf.data(), 1, buf.size(), f)) > 0)
        crc = crc32(crc, buf.data(), (uInt)n);
    fclose(f);
    return (uint32_t)crc;
}

bool NavGridEncodeMap(const NavGridEncodeParams& P, NavGridEncodeResult& R)
{
    Encoder E;
    E.mapsDir = P.mapsDir;
    const std::string dumpDir = P.stageDir;
    E.outDir = P.outDir;
    E.workDir = P.stageDir;
    E.name = P.name;
    E.map = P.map;
    E.verify = P.verify;
    const int threads = std::max(1, P.threads);
    gQuant = P.quant;
    gQuantSteep = 0;
    gQuantGround = 0;
    gQuantKept = 0;
    gQuantBarrier = 0;

    DIR* dd = opendir(dumpDir.c_str());
    std::vector<TileId> list;
    while (dirent* e = readdir(dd))
    {
        const std::string n = e->d_name;
        if (n.size() < 5 || n.substr(n.size() - 4) != ".ngs")
            continue;
        const std::string p = dumpDir + "/" + n;
        gzFile f = gzopen(p.c_str(), "rb");
        char hdr[40];
        if (gzread(f, hdr, 40) != 40)
        {
            gzclose(f);
            continue;
        }
        gzclose(f);
        int32_t w, b, id[4];
        float org[3];
        memcpy(&w, hdr + 4, 4);
        memcpy(&b, hdr + 8, 4);
        memcpy(org, hdr + 12, 12);
        memcpy(id, hdr + 24, 16);
        if (memcmp(hdr, "NGS1", 4) || id[0] != P.map)
            continue;
        TileId t;
        t.tix = (int)lround((org[0] + b * org[2]) / (TILE_CELLS * CELL));
        t.tiz = (int)lround((org[1] + b * org[2]) / (TILE_CELLS * CELL));
        t.path = p;
        list.push_back(t);
    }
    closedir(dd);
    std::sort(list.begin(), list.end(), [](const TileId& a, const TileId& b) { return a.tiz != b.tiz ? a.tiz < b.tiz : a.tix < b.tix; });
    // offmesh.txt lines of this map: "map tx,ty (x y z) (x y z) radius", both ways
    if (FILE* f = P.offMeshPath.empty() ? nullptr : fopen(P.offMeshPath.c_str(), "r"))
    {
        char buf[512];
        while (fgets(buf, sizeof(buf), f))
        {
            int mid, tx, ty;
            OffLine l;
            if (sscanf(buf, "%d %d,%d (%f %f %f) (%f %f %f) %f", &mid, &tx, &ty, &l.a[0], &l.a[1], &l.a[2], &l.b[0], &l.b[1], &l.b[2], &l.r) != 10)
                continue;
            if (mid != E.map)
                continue;
            l.both = true;
            E.offs.push_back(l);
        }
        fclose(f);
    }
    // the islands' rules (NG 26): none on a transport model's grid
    gIsl = IslandRules();
    gIsl.minLevels = P.model ? 0 : P.minIsland;
    if (P.spawns)
        gIsl.spawns = *P.spawns;
    for (const OffLine& l : E.offs)
    {
        gIsl.offEnds.push_back({ l.a[0], l.a[1], l.a[2], l.r });
        gIsl.offEnds.push_back({ l.b[0], l.b[1], l.b[2], l.r });
    }
    for (int k = 0; k < ISLAND_BUCKETS; ++k)
        gIslSt.dropped[k] = gIslSt.droppedLevels[k] = 0;
    gIslSt.keptSpawn = gIslSt.keptSpawnLevels = gIslSt.keptOff = gIslSt.keptEdge = gIslSt.keptEdgeLevels = 0;
    for (int k = 0; k < 5; ++k)
        gIslSt.below[k] = 0;
    gIslSt.emptyCells = 0;
    gIslSt.across = gIslSt.acrossParts = gIslSt.acrossLevels = 0;
    printf("map %03d: %zu tiles, %zu off-mesh lines, islands under %d levels leave the grid (%zu creature spawns)\n", E.map, list.size(),
           E.offs.size(), gIsl.minLevels, gIsl.spawns.size());
    auto par = [&](auto&& fn) {
        std::atomic<size_t> next(0);
        std::vector<std::thread> th;
        for (int k = 0; k < threads; ++k)
            th.emplace_back([&] {
                MapTerrain terr;
                terr.dir = E.mapsDir;
                terr.map = E.map;
                for (;;)
                {
                    const size_t i = next++;
                    if (i >= list.size())
                        break;
                    fn(list[i], terr);
                }
            });
        for (auto& t : th)
            t.join();
    };
    if (gIsl.minLevels > 0)
    {
        crossTileIslands(list, threads, E.islandsAcross);
        printf("islands across tile edges done\n");
        fflush(stdout);
    }
    par([&](const TileId& id, MapTerrain&) { E.passA(id); });
    printf("pass A done\n");
    fflush(stdout);
    par([&](const TileId& id, MapTerrain& terr) { E.passB(id, terr); });
    printf("pass B done\n");
    fflush(stdout);
    // pass C: off-mesh links and spawn exits as links of the start's piece, components, files
    std::map<std::pair<int, int>, std::vector<OffRec>> offTab;
    long offOk = 0, offMissing = 0;
    auto addOff = [&](int ta, int tza, uint32_t pa, int aGX, int aGZ, int ak, int tb, int tzb, uint32_t pb, int bGX, int bGZ, int bk, int kind) {
        const int dtx = tb - ta, dtz = tzb - tza;
        int code;
        if (dtx == 0 && dtz == 0) code = 0;
        else if (dtx == -1 && dtz == 0) code = 1;
        else if (dtx == 1 && dtz == 0) code = 2;
        else if (dtx == 0 && dtz == -1) code = 3;
        else if (dtx == 0 && dtz == 1) code = 4;
        else
        {
            ++offMissing;
            return;
        }
        std::vector<OffRec>& tab = offTab[{ ta, tza }];
        tab.push_back({ aGX, aGZ, bGX, bGZ, (uint8_t)ak, (uint8_t)bk, { 0, 0 } });
        E.work[{ ta, tza }].adj.push_back({ pa, AdjRec::make(pb, code, 0, kind, (int)tab.size() - 1, 0, E.groupOfPiece(tb, tzb, pb)) });
        ++offOk;
    };
    for (const OffLine& l : E.offs)
    {
        if (!l.ea.ok || !l.eb.ok)
        {
            ++offMissing;
            continue;
        }
        addOff(l.ea.tix, l.ea.tiz, l.ea.piece, l.ea.GX, l.ea.GZ, l.ea.k, l.eb.tix, l.eb.tiz, l.eb.piece, l.eb.GX, l.eb.GZ, l.eb.k, l.both ? 1 : 2);
        if (l.both)
            addOff(l.eb.tix, l.eb.tiz, l.eb.piece, l.eb.GX, l.eb.GZ, l.eb.k, l.ea.tix, l.ea.tiz, l.ea.piece, l.ea.GX, l.ea.GZ, l.ea.k, 1);
    }
    for (const Encoder::Exit& x : E.exits)
        addOff(x.tix, x.tiz, x.pa, x.aGX, x.aGZ, x.ak, x.tix, x.tiz, x.pb, x.bGX, x.bGZ, x.bk, 2);
    // components over every piece of the map
    std::map<std::pair<int, int>, uint64_t> first;
    uint64_t np = 0;
    for (auto& kv : E.work)
    {
        first[kv.first] = np;
        np += kv.second.nPieces;
    }
    std::vector<uint32_t> parent(np);
    std::iota(parent.begin(), parent.end(), 0);
    auto find = [&](uint32_t x) {
        while (parent[x] != x)
        {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    static const int dtx[5] = { 0, -1, 1, 0, 0 }, dtz[5] = { 0, 0, 0, -1, 1 };
    for (auto& kv : E.work)
        for (const auto& pa : kv.second.adj)
        {
            if (pa.second.kind() == LK_ONEWAY || pa.second.kind() == LK_SWIM)
                continue;  // one-way: joins no component (a path exists only one way); swim: the swimmers' components
            auto it = first.find({ kv.first.first + dtx[pa.second.tileCode()], kv.first.second + dtz[pa.second.tileCode()] });
            if (it == first.end())
                continue;
            uint32_t a = find((uint32_t)(first[kv.first] + pa.first)), b = find((uint32_t)(it->second + pa.second.nb()));
            if (a != b)
                parent[std::max(a, b)] = std::min(a, b);
        }
    // the second component number: links between levels that are not steep only (a filter without steep slopes)
    std::vector<uint32_t> parent2(np);
    std::iota(parent2.begin(), parent2.end(), 0);
    auto find2 = [&](uint32_t x) {
        while (parent2[x] != x)
        {
            parent2[x] = parent2[parent2[x]];
            x = parent2[x];
        }
        return x;
    };
    for (auto& kv : E.work)
        for (const auto& pa : kv.second.adj)
        {
            if (pa.second.kind() == LK_ONEWAY || pa.second.kind() == LK_SWIM || (kv.second.group[pa.first] & 2))
                continue;
            auto it = first.find({ kv.first.first + dtx[pa.second.tileCode()], kv.first.second + dtz[pa.second.tileCode()] });
            if (it == first.end())
                continue;
            auto wt = E.work.find({ kv.first.first + dtx[pa.second.tileCode()], kv.first.second + dtz[pa.second.tileCode()] });
            if (wt->second.group[pa.second.nb()] & 2)
                continue;
            uint32_t a = find2((uint32_t)(first[kv.first] + pa.first)), b = find2((uint32_t)(it->second + pa.second.nb()));
            if (a != b)
                parent2[std::max(a, b)] = std::min(a, b);
        }
    std::vector<uint32_t> dense2(np, 0xffffffff);
    uint32_t ncomp2 = 0;
    for (uint64_t r = 0; r < np; ++r)
    {
        const uint32_t root = find2((uint32_t)r);
        if (dense2[root] == 0xffffffff)
            dense2[root] = ncomp2++;
    }
    std::vector<uint32_t> dense(np, 0xffffffff);
    uint32_t ncomp = 0;
    for (uint64_t r = 0; r < np; ++r)
    {
        const uint32_t root = find((uint32_t)r);
        if (dense[root] == 0xffffffff)
            dense[root] = ncomp++;
    }
    // ngswim: the swimmers' components, with the swim links: over every piece (3), and over the pieces without steep
    // levels (4)
    std::vector<uint32_t> parent3(np), parent4(np);
    auto findIn = [](std::vector<uint32_t>& par, uint32_t x) {
        while (par[x] != x)
        {
            par[x] = par[par[x]];
            x = par[x];
        }
        return x;
    };
    for (int variant = 3; variant <= 4; ++variant)
    {
        std::vector<uint32_t>& par = variant == 3 ? parent3 : parent4;
        std::iota(par.begin(), par.end(), 0);
        for (auto& kv : E.work)
            for (const auto& pa : kv.second.adj)
            {
                if (pa.second.kind() == LK_ONEWAY || (variant == 4 && (kv.second.group[pa.first] & 2)))
                    continue;
                const std::pair<int, int> nk{ kv.first.first + dtx[pa.second.tileCode()], kv.first.second + dtz[pa.second.tileCode()] };
                auto it = first.find(nk);
                if (it == first.end())
                    continue;
                if (variant == 4 && (E.work.find(nk)->second.group[pa.second.nb()] & 2))
                    continue;
                const uint32_t a = findIn(par, (uint32_t)(first[kv.first] + pa.first)), b = findIn(par, (uint32_t)(it->second + pa.second.nb()));
                if (a != b)
                    par[std::max(a, b)] = std::min(a, b);
            }
    }
    std::vector<uint32_t> dense3(np, 0xffffffff), dense4(np, 0xffffffff);
    uint32_t ncomp3 = 0, ncomp4 = 0;
    for (uint64_t r = 0; r < np; ++r)
    {
        const uint32_t r3 = findIn(parent3, (uint32_t)r), r4 = findIn(parent4, (uint32_t)r);
        if (dense3[r3] == 0xffffffff)
            dense3[r3] = ncomp3++;
        if (dense4[r4] == 0xffffffff)
            dense4[r4] = ncomp4++;
    }
    // the coarse level: per tile, the connected sets of pieces of each 64 x 64 cluster (by the piece's lower corner)
    {
        std::vector<std::pair<int, int>> tk;
        for (auto& kv : E.work)
            tk.push_back(kv.first);
        std::atomic<size_t> cn(0);
        std::vector<std::thread> ct;
        for (int k = 0; k < threads; ++k)
            ct.emplace_back([&] {
                for (;;)
                {
                    const size_t i = cn++;
                    if (i >= tk.size())
                        break;
                    TileWork& tw = E.work[tk[i]];
                    const uint32_t n = tw.nPieces;
                    if (!n)
                        continue;
                    auto cl = [&](uint32_t p) { return (tw.rx0[p] / CLUSTER) + (tw.rz0[p] / CLUSTER) * 64; };
                    std::vector<uint32_t> up(n);
                    std::iota(up.begin(), up.end(), 0);
                    auto fd = [&](uint32_t x) {
                        while (up[x] != x)
                        {
                            up[x] = up[up[x]];
                            x = up[x];
                        }
                        return x;
                    };
                    for (const auto& pa : tw.adj)
                        if (pa.second.tileCode() == 0 && pa.second.kind() == 0 && cl(pa.first) == cl(pa.second.nb()) &&
                            ((tw.group[pa.first] & 2) != 0) == ((tw.group[pa.second.nb()] & 2) != 0))
                        {
                            const uint32_t a = fd(pa.first), b = fd(pa.second.nb());
                            if (a != b)
                                up[std::max(a, b)] = std::min(a, b);
                        }
                    tw.coarse.assign(n, 0);
                    std::vector<int32_t> dn(n, -1);
                    std::vector<double> sx, sz, sa;
                    std::vector<uint8_t> grp;
                    for (uint32_t p = 0; p < n; ++p)
                    {
                        const uint32_t r = fd(p);
                        if (dn[r] < 0)
                        {
                            dn[r] = (int32_t)sx.size();
                            sx.push_back(0);
                            sz.push_back(0);
                            sa.push_back(0);
                            grp.push_back(0);
                        }
                        const int c = dn[r];
                        if (c > 65535)
                        {
                            fprintf(stderr, "too many coarse nodes in a tile\n");
                            exit(1);
                        }
                        tw.coarse[p] = (uint16_t)c;
                        const double a = (double)(tw.rx1[p] - tw.rx0[p] + 1) * (tw.rz1[p] - tw.rz0[p] + 1);
                        sx[c] += a * (tw.rx0[p] + tw.rx1[p] + 1) / 2.0;
                        sz[c] += a * (tw.rz0[p] + tw.rz1[p] + 1) / 2.0;
                        sa[c] += a;
                        grp[c] |= tw.group[p];
                    }
                    tw.nCoarse = (uint32_t)sx.size();
                    tw.crec.resize(tw.nCoarse);
                    for (uint32_t c = 0; c < tw.nCoarse; ++c)
                    {
                        tw.crec[c].cx = (uint16_t)std::min(1999.0, sx[c] / sa[c]);
                        tw.crec[c].cz = (uint16_t)std::min(1999.0, sz[c] / sa[c]);
                        tw.crec[c].group = grp[c];
                    }
                }
            });
        for (auto& t : ct)
            t.join();
    }
    // the one-way links as pairs of components (from, to): a path from the first to the second exists
    std::vector<uint32_t> exitPairs, exitPairs2, exitPairs3, exitPairs4;
    for (auto& kv : E.work)
        for (const auto& pa : kv.second.adj)
            if (pa.second.kind() == LK_ONEWAY)
            {
                auto it = first.find({ kv.first.first + dtx[pa.second.tileCode()], kv.first.second + dtz[pa.second.tileCode()] });
                if (it == first.end())
                    continue;
                const uint32_t pf = (uint32_t)(first[kv.first] + pa.first), pt = (uint32_t)(it->second + pa.second.nb());
                exitPairs.push_back(dense[find(pf)]);
                exitPairs.push_back(dense[find(pt)]);
                exitPairs2.push_back(dense2[find2(pf)]);
                exitPairs2.push_back(dense2[find2(pt)]);
                exitPairs3.push_back(dense3[findIn(parent3, pf)]);
                exitPairs3.push_back(dense3[findIn(parent3, pt)]);
                exitPairs4.push_back(dense4[findIn(parent4, pf)]);
                exitPairs4.push_back(dense4[findIn(parent4, pt)]);
            }
    Stats& T = E.total;
    T.offLinks = offOk;
    T.offMissing = offMissing;
    std::vector<std::pair<int, int>> keys;
    for (auto& kv : E.work)
        keys.push_back(kv.first);
    std::atomic<size_t> next(0);
    std::mutex sm;
    std::vector<std::string> written;
    std::vector<std::thread> th;
    for (int k = 0; k < threads; ++k)
        th.emplace_back([&] {
            for (;;)
            {
                const size_t ki = next++;
                if (ki >= keys.size())
                    break;
                const auto key = keys[ki];
                TileWork& tw = E.work[key];
                char name[256];
                snprintf(name, sizeof(name), "%s/%s_%02d_%02d.tmp", E.workDir.c_str(), E.name.c_str(), key.first + 32, key.second + 32);
                FILE* f = fopen(name, "rb");
                if (!f)
                    continue;
                uint32_t hdr[6];
                float hbase;
                fread(hdr, sizeof(hdr), 1, f);
                fread(&hbase, 4, 1, f);
                std::vector<BlockEntry> entries(NBLOCKS);
                fread(entries.data(), sizeof(BlockEntry), NBLOCKS, f);
                std::vector<uint8_t> blob(hdr[1]), lists(hdr[2]);
                fread(blob.data(), 1, blob.size(), f);
                fread(lists.data(), 1, lists.size(), f);
                std::vector<int32_t> rr((size_t)hdr[0] * 5);
                fread(rr.data(), 4, rr.size(), f);
                fclose(f);
                remove(name);
                const uint32_t n = hdr[0];
                if (n == 0)
                    continue;
                // components
                std::vector<uint32_t> comps;
                std::map<uint32_t, uint32_t> cidx;
                std::vector<PieceRec> pieces(n);
                for (uint32_t p = 0; p < n; ++p)
                {
                    const uint32_t c = dense[find((uint32_t)(first[key] + p))];
                    auto it = cidx.find(c);
                    if (it == cidx.end())
                    {
                        it = cidx.emplace(c, (uint32_t)comps.size()).first;
                        comps.push_back(c);
                    }
                    if (it->second > 65535)
                    {
                        fprintf(stderr, "too many components in a tile\n");
                        exit(1);
                    }
                    pieces[p] = PieceRec::make(rr[p * 5], rr[p * 5 + 1], rr[p * 5 + 2], rr[p * 5 + 3], (uint8_t)rr[p * 5 + 4], it->second);
                }
                std::vector<uint32_t> comps2;
                std::map<uint32_t, uint32_t> cidx2;
                std::vector<uint16_t> pieceComp2(n);
                for (uint32_t p = 0; p < n; ++p)
                {
                    // a steep piece has no second component (a filter that excludes steep levels never meets it)
                    if (rr[p * 5 + 4] & 2)
                    {
                        pieceComp2[p] = 0xffff;
                        continue;
                    }
                    const uint32_t c = dense2[find2((uint32_t)(first[key] + p))];
                    auto it = cidx2.find(c);
                    if (it == cidx2.end())
                    {
                        it = cidx2.emplace(c, (uint32_t)comps2.size()).first;
                        comps2.push_back(c);
                    }
                    if (it->second > 65534)
                    {
                        fprintf(stderr, "too many components without steep levels in a tile\n");
                        exit(1);
                    }
                    pieceComp2[p] = (uint16_t)it->second;
                }
                // ngswim: the swimmers' components (every piece; and without steep pieces, 0xffff for a steep one)
                std::vector<uint32_t> comps3, comps4;
                std::vector<uint16_t> pieceComp3(n), pieceComp4(n);
                {
                    std::map<uint32_t, uint32_t> cidx3, cidx4;
                    for (uint32_t p = 0; p < n; ++p)
                    {
                        const uint32_t g = (uint32_t)(first[key] + p);
                        const uint32_t c3 = dense3[findIn(parent3, g)];
                        auto it3 = cidx3.find(c3);
                        if (it3 == cidx3.end())
                        {
                            it3 = cidx3.emplace(c3, (uint32_t)comps3.size()).first;
                            comps3.push_back(c3);
                        }
                        if (it3->second > 65534)
                        {
                            fprintf(stderr, "too many swimmers' components in a tile\n");
                            exit(1);
                        }
                        pieceComp3[p] = (uint16_t)it3->second;
                        if (rr[p * 5 + 4] & 2)
                        {
                            pieceComp4[p] = 0xffff;
                            continue;
                        }
                        const uint32_t c4 = dense4[findIn(parent4, g)];
                        auto it4 = cidx4.find(c4);
                        if (it4 == cidx4.end())
                        {
                            it4 = cidx4.emplace(c4, (uint32_t)comps4.size()).first;
                            comps4.push_back(c4);
                        }
                        if (it4->second > 65534)
                        {
                            fprintf(stderr, "too many swimmers' components without steep levels in a tile\n");
                            exit(1);
                        }
                        pieceComp4[p] = (uint16_t)it4->second;
                    }
                }
                // by piece, then by the link itself: the neighbours' threads append their links in any order
                std::sort(tw.adj.begin(), tw.adj.end(), [](const std::pair<uint32_t, AdjRec>& a, const std::pair<uint32_t, AdjRec>& b) {
                    return a.first != b.first ? a.first < b.first : a.second.v < b.second.v;
                });
                std::vector<uint32_t> adjStart(n + 1, 0);
                std::vector<AdjPacked> adj;
                std::vector<SwimRec> swims;
                adj.reserve(tw.adj.size());
                for (const auto& pa : tw.adj)
                {
                    const AdjRec& a = pa.second;
                    int off = a.lo(), len = 0;
                    if (a.kind() == LK_SWIM)
                    {
                        // its line and run in the tile's swim table, in link order
                        if (swims.size() >= (1u << 19))
                        {
                            fprintf(stderr, "more than 524,288 swim runs in a tile\n");
                            exit(1);
                        }
                        adj.push_back(AdjPacked::makeSwim(a.nb(), a.tileCode(), a.dir(), (uint32_t)swims.size()));
                        adjStart[pa.first + 1]++;
                        swims.push_back({ (uint16_t)a.swimLine(), (uint16_t)a.lo(), (uint16_t)a.swimHi(), (uint16_t)a.swimGap() });
                        continue;
                    }
                    else if (a.kind() == LK_PORTAL)
                    {
                        const int start = (a.dir() == 0 || a.dir() == 2) ? tw.rz0[pa.first] : tw.rx0[pa.first];
                        off = a.lo() - start;
                        len = a.hi() - a.lo();
                        if (off < 0 || off > 255 || len < 0 || len > 255)
                        {
                            fprintf(stderr, "link run outside its piece's side\n");
                            exit(1);
                        }
                    }
                    else if (off > 255)
                    {
                        fprintf(stderr, "more than 256 off-mesh links in a tile\n");
                        exit(1);
                    }
                    adj.push_back(AdjPacked::make(a.nb(), a.tileCode(), a.dir(), a.kind(), off, len));
                    adjStart[pa.first + 1]++;
                }
                for (uint32_t p = 0; p < n; ++p)
                    adjStart[p + 1] += adjStart[p];
                // find, not operator[]: the writer threads share offTab, and an insertion from two threads at once
                // corrupts the map (round 3: pass C hung on map 1)
                static const std::vector<OffRec> noOff;
                const auto ot = offTab.find(key);
                const std::vector<OffRec>& otab = ot == offTab.end() ? noOff : ot->second;
                // coarse links: the coarse nodes of the two ends of every piece link, when they differ
                // per pair of coarse nodes the longest portal run between their pieces (its line and run, tile-local),
                // so the coarse search can enter a node on a real crossing; an off-mesh link has no run (kind 1)
                std::map<std::pair<uint32_t, uint32_t>, CoarseLink> cbest;
                for (const auto& pa : tw.adj)
                {
                    const AdjRec& a = pa.second;
                    const int code = a.tileCode();
                    const uint32_t mine = tw.coarse[pa.first];
                    auto it = E.work.find({ key.first + dtx[code], key.second + dtz[code] });
                    if (it == E.work.end() || a.nb() >= it->second.coarse.size())
                        continue;
                    const uint32_t theirs = it->second.coarse[a.nb()];
                    if (code == 0 && theirs == mine)
                        continue;
                    const bool swim = a.kind() == LK_SWIM;
                    const std::pair<uint32_t, uint32_t> k2{ mine, theirs | (uint32_t)code << 24 | (uint32_t)(swim ? 1 : 0) << 27 };
                    CoarseLink cl2;
                    cl2.w0 = theirs | (uint32_t)code << 24 | (uint32_t)a.dir() << 27 | (uint32_t)(a.kind() == LK_OFFMESH || a.kind() == LK_ONEWAY ? 1 : 0) << 29 |
                             (uint32_t)(swim ? 1 : 0) << 30;
                    int line = 0, lo = 0, len = 0;
                    if (a.kind() == LK_PORTAL || swim)
                    {
                        const uint32_t p = pa.first;
                        line = swim ? a.swimLine() : a.dir() == 0 ? tw.rx0[p] : a.dir() == 2 ? tw.rx1[p] + 1 : a.dir() == 3 ? tw.rz0[p] : tw.rz1[p] + 1;
                        lo = a.lo();
                        len = (swim ? a.swimHi() : a.hi()) - a.lo();
                    }
                    cl2.w1 = (uint32_t)line | (uint32_t)lo << 11 | (uint32_t)len << 22;
                    auto bt = cbest.find(k2);
                    if (bt == cbest.end() || (int)((bt->second.w1 >> 22) & 511) < len)
                        cbest[k2] = cl2;
                }
                std::vector<uint32_t> cadjStart(tw.nCoarse + 1, 0);
                std::vector<CoarseLink> cadj;
                long swimCoarse = 0;
                for (const auto& c : cbest)
                {
                    cadj.push_back(c.second);
                    cadjStart[c.first.first + 1]++;
                    swimCoarse += (c.second.w0 >> 30) & 1;
                }
                for (uint32_t c = 0; c < tw.nCoarse; ++c)
                    cadjStart[c + 1] += cadjStart[c];
                // the file: header, entries, blob = cells, pieces, adjStart, adj, lists, comps, off-mesh, 8 bytes pad
                TileHeader th2{};
                memcpy(th2.magic, "NGT1", 4);
                th2.version = VERSION;
                {
                    // the server's .map file of the tile's middle, whose heights the derived levels repeat
                    const float wy = (float)((key.first * TILE_CELLS + TILE_CELLS / 2) * CELL), wx = (float)((key.second * TILE_CELLS + TILE_CELLS / 2) * CELL);
                    const int gx = (int)(32 - wx / 533.33333f), gy = (int)(32 - wy / 533.33333f);
                    char mp[64];
                    snprintf(mp, sizeof(mp), "/%03d%02d%02d.map", E.map, gx, gy);
                    th2.mapCrc = (gx >= 0 && gy >= 0 && gx < 64 && gy < 64) ? fileCrc(E.mapsDir + mp) : 0;
                }
                th2.map = E.map;
                th2.tix = key.first;
                th2.tiz = key.second;
                th2.hbase = hbase;
                auto align8 = [&]() {
                    while (blob.size() & 7)
                        blob.push_back(0);
                };
                align8();
                th2.nPieces = n;
                th2.piecesOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)pieces.data(), (const uint8_t*)(pieces.data() + n));
                blob.insert(blob.end(), (const uint8_t*)adjStart.data(), (const uint8_t*)(adjStart.data() + n + 1));
                align8();
                th2.nAdj = (uint32_t)adj.size();
                th2.adjOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)adj.data(), (const uint8_t*)(adj.data() + adj.size()));
                th2.listsOff = (uint32_t)blob.size();
                th2.listsSize = (uint32_t)lists.size();
                blob.insert(blob.end(), lists.begin(), lists.end());
                while (blob.size() & 3)
                    blob.push_back(0);
                th2.nComps = (uint32_t)comps.size();
                th2.compsOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)comps.data(), (const uint8_t*)(comps.data() + comps.size()));
                th2.nOff = (uint32_t)otab.size();
                th2.offOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)otab.data(), (const uint8_t*)(otab.data() + otab.size()));
                while (blob.size() & 3)
                    blob.push_back(0);
                th2.nCoarse = tw.nCoarse;
                th2.coarseOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)tw.crec.data(), (const uint8_t*)(tw.crec.data() + tw.crec.size()));
                blob.insert(blob.end(), (const uint8_t*)cadjStart.data(), (const uint8_t*)(cadjStart.data() + cadjStart.size()));
                th2.nCAdj = (uint32_t)cadj.size();
                th2.cadjOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)cadj.data(), (const uint8_t*)(cadj.data() + cadj.size()));
                th2.pieceCoarseOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)tw.coarse.data(), (const uint8_t*)(tw.coarse.data() + tw.coarse.size()));
                while (blob.size() & 3)
                    blob.push_back(0);
                th2.exitsOff = (uint32_t)blob.size();
                th2.nExits = (uint32_t)exitPairs.size() / 2;
                blob.insert(blob.end(), (const uint8_t*)exitPairs.data(), (const uint8_t*)(exitPairs.data() + exitPairs.size()));
                th2.exits2Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)exitPairs2.data(), (const uint8_t*)(exitPairs2.data() + exitPairs2.size()));
                th2.nComps2 = (uint32_t)comps2.size();
                th2.comps2Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)comps2.data(), (const uint8_t*)(comps2.data() + comps2.size()));
                th2.pieceComp2Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)pieceComp2.data(), (const uint8_t*)(pieceComp2.data() + pieceComp2.size()));
                while (blob.size() & 3)
                    blob.push_back(0);
                th2.exits3Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)exitPairs3.data(), (const uint8_t*)(exitPairs3.data() + exitPairs3.size()));
                th2.exits4Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)exitPairs4.data(), (const uint8_t*)(exitPairs4.data() + exitPairs4.size()));
                th2.nComps3 = (uint32_t)comps3.size();
                th2.comps3Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)comps3.data(), (const uint8_t*)(comps3.data() + comps3.size()));
                th2.nComps4 = (uint32_t)comps4.size();
                th2.comps4Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)comps4.data(), (const uint8_t*)(comps4.data() + comps4.size()));
                th2.pieceComp3Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)pieceComp3.data(), (const uint8_t*)(pieceComp3.data() + pieceComp3.size()));
                th2.pieceComp4Off = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)pieceComp4.data(), (const uint8_t*)(pieceComp4.data() + pieceComp4.size()));
                while (blob.size() & 7)
                    blob.push_back(0);
                th2.nSwim = (uint32_t)swims.size();
                th2.swimOff = (uint32_t)blob.size();
                blob.insert(blob.end(), (const uint8_t*)swims.data(), (const uint8_t*)(swims.data() + swims.size()));
                for (int q = 0; q < 8; ++q)
                    blob.push_back(0);
                th2.blobSize = (uint32_t)blob.size();
                th2.flags = hdr[3];
                // the sparse block table: the bitmap of the blocks that are not empty, the set bits before each word,
                // their entries
                std::vector<uint64_t> present(BITMAP_WORDS, 0);
                std::vector<BlockEntry> dense;
                for (int bi = 0; bi < NBLOCKS; ++bi)
                    if (entries[bi].type() != BT_EMPTY)
                    {
                        present[bi >> 6] |= 1ull << (bi & 63);
                        dense.push_back(entries[bi]);
                    }
                std::vector<uint32_t> rank((BITMAP_WORDS * 4 + 7) / 8 * 2, 0);
                for (int w = 0, c = 0; w < BITMAP_WORDS; ++w)
                {
                    rank[w] = (uint32_t)c;
                    c += popcount64(present[w]);
                }
                th2.nBlocks = (uint32_t)dense.size();
                char out[256];
                // written as a part file; the verify renames it or deletes it
                snprintf(out, sizeof(out), "%s/%s_%02d_%02d.ngt.part", E.outDir.c_str(), E.name.c_str(), key.first + 32, key.second + 32);
                FILE* g = fopen(out, "wb");
                fwrite(&th2, sizeof(th2), 1, g);
                fwrite(present.data(), 8, present.size(), g);
                fwrite(rank.data(), 4, rank.size(), g);
                fwrite(dense.data(), sizeof(BlockEntry), dense.size(), g);
                fwrite(blob.data(), 1, blob.size(), g);
                fclose(g);
                std::lock_guard<std::mutex> lg(sm);
                T.pieces += n;
                T.adj += adj.size();
                T.pieceBytes += n * (sizeof(PieceRec) + 4) + 4;
                T.adjBytes += adj.size() * sizeof(AdjPacked);
                T.compBytes += comps.size() * 4 + comps2.size() * 4 + n * 2 + exitPairs2.size() * 4 + comps3.size() * 4 + comps4.size() * 4 + n * 4 +
                               exitPairs3.size() * 4 + exitPairs4.size() * 4;
                T.swimCoarse += swimCoarse;
                T.offBytes += otab.size() * sizeof(OffRec);
                T.swimBytes += swims.size() * sizeof(SwimRec);
                T.coarseBytes += tw.crec.size() * sizeof(CoarseRec) + cadjStart.size() * 4 + cadj.size() * sizeof(CoarseLink) + tw.coarse.size() * 2;
                T.coarse += tw.nCoarse;
                T.entryBytes += blockTableBytes(th2.nBlocks);
                T.fileBytes += sizeof(th2) + blockTableBytes(th2.nBlocks) + blob.size();
                written.push_back(out);
            }
        });
    for (auto& t : th)
        t.join();
    printf("pass C done: %zu files\n", written.size());
    fflush(stdout);
    // verify: every own level, its piece, every piece convex, every portal inside the tile linked
    std::vector<long> tileErrors(written.size(), 0);
    if (E.verify)
    {
        // the server's terrain heights the derived levels repeat, read once for all verify threads
        FileTerrain verifyTerrain;
        verifyTerrain.load(E.mapsDir, E.map);
        std::atomic<size_t> vn(0);
        std::vector<std::thread> vt;
        std::map<std::pair<int, int>, std::string> dumpOf;
        for (const TileId& t : list)
            dumpOf[{ t.tix, t.tiz }] = t.path;
        for (int k = 0; k < threads; ++k)
            vt.emplace_back([&] {
                for (;;)
                {
                    const size_t wi = vn++;
                    if (wi >= written.size())
                        break;
                    Stats st;
                    MapData md;
                    md.map = E.map;
                    md.terr = &verifyTerrain;
                    LocalCache cache(1 << 30);
                    View mb(md, cache);
                    auto t = std::make_unique<TileB>();
                    if (!t->load(written[wi], false))
                    {
                        tileErrors[wi] = 1;
                        continue;
                    }
                    const TileB* tp = t.get();
                    const int tix = tp->h.tix, tiz = tp->h.tiz;
                    md.tiles[tix + 32][tiz + 32] = std::move(t);
                    Dump d;
                    const auto dp = dumpOf.find({ tix, tiz });
                    if (dp == dumpOf.end() || !d.read(dp->second))
                    {
                        tileErrors[wi] = 1;
                        continue;
                    }
                    dropIslands(d, tix, tiz, E.acrossOf(tix, tiz), false);
                    prepareStage(d);
                    OwnView o(d);
                    std::vector<int32_t> piece;
                    std::vector<TPieceRect> rects;
                    tilePieces(o, gCap, piece, rects);
                    const int GX0 = (tix + 32) * TILE_CELLS, GZ0 = (tiz + 32) * TILE_CELLS;
                    for (int j = 0; j < TILE_CELLS; ++j)
                    {
                        if ((j & 15) == 0)
                        {
                            cache.clear();
                            mb.beginQuery();
                        }
                        for (int i = 0; i < TILE_CELLS; ++i)
                        {
                            CellRef r = mb.cell(GX0 + i, GZ0 + j);
                            if ((uint32_t)r.n != o.n(i, j))
                            {
                                st.verifyErrors++;
                                continue;
                            }
                            for (int k = 0; k < r.n; ++k)
                            {
                                const DLevel& L = o.L(i, j, k);
                                st.verifyLevels++;
                                bool ok = mb.area(r, k) == storedArea(L);
                                ok = ok && View::pieceId(r, k) == (uint32_t)piece[o.s(i, j) + k];
                                if (i > 0)
                                    ok = ok && mb.link(GX0 + i, GZ0 + j, r, k, 0) == (L.con[0] == 0xff ? -1 : (int)L.con[0]);
                                if (j > 0)
                                    ok = ok && mb.link(GX0 + i, GZ0 + j, r, k, 3) == (L.con[3] == 0xff ? -1 : (int)L.con[3]);
                                if (i + 1 < TILE_CELLS)
                                    ok = ok && mb.link(GX0 + i, GZ0 + j, r, k, 2) == (L.con[2] == 0xff ? -1 : (int)L.con[2]);
                                if (j + 1 < TILE_CELLS)
                                    ok = ok && mb.link(GX0 + i, GZ0 + j, r, k, 1) == (L.con[1] == 0xff ? -1 : (int)L.con[1]);
                                const float h = mb.height(GX0 + i, GZ0 + j, r, k);
                                const double err = fabs((double)h - L.t);
                                st.maxHeightErr = std::max(st.maxHeightErr, err);
                                ok = ok && err <= 0.5 / HQ + DERIVE_TOL;
                                if (!ok)
                                    st.verifyErrors++;
                            }
                        }
                    }
                    // pieces convex: every cell of the rectangle holds one level of the piece, links inside present
                    auto levelOf = [&](int i, int j, uint32_t p) {
                        int found = -1, n = 0;
                        for (uint32_t k = 0; k < o.n(i, j); ++k)
                            if ((uint32_t)piece[o.s(i, j) + k] == p)
                            {
                                found = (int)k;
                                ++n;
                            }
                        return n == 1 ? found : -1;
                    };
                    for (uint32_t p = 0; p < tp->h.nPieces; ++p)
                    {
                        const PieceRec& pr = tp->pieces[p];
                        st.verifyPieces++;
                        bool ok = true;
                        for (int j = pr.z0(); j <= pr.z1() && ok; ++j)
                            for (int i = pr.x0(); i <= pr.x1() && ok; ++i)
                            {
                                const int k = levelOf(i, j, p);
                                if (k < 0)
                                    ok = false;
                                else if ((i < pr.x1() && o.L(i, j, k).con[2] != levelOf(i + 1, j, p)) ||
                                         (j < pr.z1() && o.L(i, j, k).con[1] != levelOf(i, j + 1, p)))
                                    ok = false;
                            }
                        if (!ok)
                            st.verifyPieceErrors++;
                        // its portals inside the tile: every cell pair of the run linked between the two pieces
                        for (uint32_t q = tp->adjStart[p]; q < tp->adjStart[p + 1]; ++q)
                        {
                            const AdjPacked a = tp->adj[q];
                            if (a.kind() != 0 || a.tileCode() != 0)
                                continue;
                            const int alo = ((a.dir() == 0 || a.dir() == 2) ? pr.z0() : pr.x0()) + a.off(), ahi = alo + a.len();
                            st.verifyPortals++;
                            bool pok = true;
                            for (int along = alo; along <= ahi && pok; ++along)
                            {
                                int i, j, ni, nj, dir;
                                dir = a.dir();
                                if (dir == 0) { i = pr.x0(); j = along; }
                                else if (dir == 2) { i = pr.x1(); j = along; }
                                else if (dir == 3) { i = along; j = pr.z0(); }
                                else { i = along; j = pr.z1(); }
                                ni = i + (dir == 0 ? -1 : dir == 2 ? 1 : 0);
                                nj = j + (dir == 3 ? -1 : dir == 1 ? 1 : 0);
                                const int k = levelOf(i, j, p), nk = (ni >= 0 && nj >= 0 && ni < TILE_CELLS && nj < TILE_CELLS) ? levelOf(ni, nj, a.nb()) : -1;
                                if (k < 0 || nk < 0 || o.L(i, j, k).con[dir] != nk)
                                    pok = false;
                            }
                            if (!pok)
                                st.verifyPortalErrors++;
                        }
                    }
                    // ngswim: its swim runs inside the tile: every cell pair of the run a swim pair of the stage
                    for (uint32_t p = 0; p < tp->h.nPieces; ++p)
                    {
                        const PieceRec& pr = tp->pieces[p];
                        for (uint32_t q = tp->adjStart[p]; q < tp->adjStart[p + 1]; ++q)
                        {
                            const AdjPacked a = tp->adj[q];
                            if (a.kind() != LK_SWIM || a.tileCode() != 0)
                                continue;
                            const SwimRec& sr = tp->swim[a.swimIndex()];
                            st.verifySwims++;
                            bool sok = true;
                            for (int along = sr.lo; along <= sr.hi && sok; ++along)
                            {
                                const int dir = a.dir();
                                // the cell next to the line on this piece's side, and the cell gap cells beyond it
                                int i, j;
                                if (dir == 0) { i = sr.line; j = along; }
                                else if (dir == 2) { i = sr.line - 1; j = along; }
                                else if (dir == 3) { i = along; j = sr.line; }
                                else { i = along; j = sr.line - 1; }
                                const int ni = i + dirX(dir) * sr.gap, nj = j + dirZ(dir) * sr.gap;
                                const int k = levelOf(i, j, p), nk = (ni >= 0 && nj >= 0 && ni < TILE_CELLS && nj < TILE_CELLS) ? levelOf(ni, nj, a.nb()) : -1;
                                bool found = false;
                                if (k >= 0 && nk >= 0)
                                    forSwims(o, i, j, (uint32_t)k, dir, [&](int kb, int gap) { found = found || (kb == nk && gap == sr.gap); });
                                sok = found;
                            }
                            if (!sok)
                                st.verifySwimErrors++;
                        }
                    }
                    tileErrors[wi] = st.verifyErrors + st.verifyPieceErrors + st.verifyPortalErrors + st.verifySwimErrors;
                    std::lock_guard<std::mutex> lg(sm);
                    T.verifyLevels += st.verifyLevels;
                    T.verifyErrors += st.verifyErrors;
                    T.verifyPieces += st.verifyPieces;
                    T.verifyPieceErrors += st.verifyPieceErrors;
                    T.verifyPortals += st.verifyPortals;
                    T.verifyPortalErrors += st.verifyPortalErrors;
                    T.verifySwims += st.verifySwims;
                    T.verifySwimErrors += st.verifySwimErrors;
                    T.maxHeightErr = std::max(T.maxHeightErr, st.maxHeightErr);
                }
            });
        for (auto& t : vt)
            t.join();
    }
    // the verify's verdict: a tile with an error is not written
    std::vector<MapIndexTile> index;
    long failed = 0;
    for (size_t wi = 0; wi < written.size(); ++wi)
    {
        const std::string part = written[wi], final = part.substr(0, part.size() - 5);
        TileHeader th{};
        if (FILE* f = fopen(part.c_str(), "rb"))
        {
            if (fread(&th, sizeof(th), 1, f) != 1)
                tileErrors[wi] = 1;
            fclose(f);
        }
        if (tileErrors[wi])
        {
            remove(part.c_str());
            ++failed;
            printf("%s: %ld verify errors, not written\n", final.c_str(), tileErrors[wi]);
            continue;
        }
        rename(part.c_str(), final.c_str());
        struct stat sb;
        MapIndexTile it{};
        it.tix = th.tix;
        it.tiz = th.tiz;
        it.fileSize = stat(final.c_str(), &sb) == 0 ? (uint32_t)sb.st_size : 0;
        it.crc = fileCrc(final);
        it.mapCrc = th.mapCrc;
        index.push_back(it);
    }
    std::sort(index.begin(), index.end(), [](const MapIndexTile& a, const MapIndexTile& b) { return a.tiz != b.tiz ? a.tiz < b.tiz : a.tix < b.tix; });
    {
        MapIndexHeader ih{};
        memcpy(ih.magic, "NGM1", 4);
        ih.version = VERSION;
        ih.map = E.map;
        ih.nTiles = (uint32_t)index.size();
        ih.quant = (uint32_t)gQuant;
        ih.pieceCap = (uint32_t)gCap;
        ih.cluster = CLUSTER;
        ih.flags = P.model ? 1 : 0;
        ih.levels = (uint64_t)T.levels;
        ih.pieces = (uint64_t)T.pieces;
        ih.components = ncomp;
        ih.components2 = ncomp2;
        ih.components3 = ncomp3;
        ih.components4 = ncomp4;
        ih.offMeshLines = (uint32_t)E.offs.size();
        ih.offMeshLinks = (uint32_t)T.offLinks;
        const std::string ip = E.outDir + "/" + E.name + ".ngm";
        FILE* f = fopen(ip.c_str(), "wb");
        if (f)
        {
            fwrite(&ih, sizeof(ih), 1, f);
            fwrite(index.data(), sizeof(MapIndexTile), index.size(), f);
            fclose(f);
        }
        else
            ++failed;
    }
    // the reports: the statistics, every border disagreement
    mkdir(P.reportDir.c_str(), 0775);
    FILE* sf = fopen((P.reportDir + "/" + E.name + "-stats.txt").c_str(), "w");
    for (FILE* o : { stdout, sf })
    {
        if (!o)
            continue;
        fprintf(o, "%s map %d tiles %ld levels %ld (derived %ld, carried by models %ld) pieces %ld links %ld components %u (without steep %u) cap %d steep quantization %d\n",
                E.name.c_str(), E.map, T.tiles, T.levels, T.derived, T.modelLevels, T.pieces, T.adj, ncomp, ncomp2, gCap, gQuant);
        fprintf(o, "blocks empty %ld uniform %ld sheet %ld general %ld\n", T.blocks[0], T.blocks[1], T.blocks[3], T.blocks[2]);
        fprintf(o, "steep quantization: steep to ground %ld, ground to steep %ld, ground kept for passages %ld, steep kept for barriers %ld\n",
                gQuantSteep.load() / (E.verify ? 3 : 2), gQuantGround.load() / (E.verify ? 3 : 2), gQuantKept.load() / (E.verify ? 3 : 2),
                gQuantBarrier.load() / (E.verify ? 3 : 2));
        fprintf(o, "bytes %ld: entries %ld, cells %ld, piece lists %ld, pieces %ld, links %ld, components %ld, off-mesh %ld\n", T.fileBytes,
                T.entryBytes, T.cellBytes - T.entryBytes, T.listBytes, T.pieceBytes, T.adjBytes, T.compBytes, T.offBytes);
        fprintf(o, "coarse nodes %ld, %ld bytes (in the total)\n", T.coarse, T.coarseBytes);
        fprintf(o, "off-mesh links %ld (offmesh.txt lines and spawn exits; %ld not placed)\n", T.offLinks, T.offMissing);
        fprintf(o, "cross-tile links agree %ld mine-only %ld theirs-only %ld no-level %ld\n", T.xAgree, T.xMineOnly, T.xTheirsOnly, T.xNoLevel);
        fprintf(o, "swim pairs %ld (inside tiles; %ld across more than one cell; %ld such left out across a tile edge), swim runs %ld (%ld bytes), cross-tile swim pairs agree %ld not agreed %ld, swim coarse links %ld, swimmers' components %u (without steep %u)\n",
                T.swimPairs, T.swimGapPairs, T.swimEdgeGaps, T.swimRuns, T.swimBytes, T.xSwimAgree, T.xSwimMiss, T.swimCoarse, ncomp3, ncomp4);
        if (gIsl.minLevels > 0)
        {
            long n = 0, nl = 0;
            fprintf(o, "islands under %d levels dropped by size (levels):", gIsl.minLevels);
            for (int k = 0; k < ISLAND_BUCKETS; ++k)
            {
                if (gIslandBounds[k] >= gIsl.minLevels)
                    break;
                fprintf(o, " %d+ %ld (%ld)", gIslandBounds[k], gIslSt.dropped[k].load(), gIslSt.droppedLevels[k].load());
                n += gIslSt.dropped[k];
                nl += gIslSt.droppedLevels[k];
            }
            fprintf(o, "; total %ld (%ld levels); across tile edges %ld (%ld parts, %ld levels); kept for a creature spawn %ld (%ld levels), for an off-mesh line %ld, reaching into the border ring %ld (%ld levels)\n",
                    n, nl, gIslSt.across, gIslSt.acrossParts, gIslSt.acrossLevels, gIslSt.keptSpawn.load(), gIslSt.keptSpawnLevels.load(),
                    gIslSt.keptOff.load(), gIslSt.keptEdge.load(), gIslSt.keptEdgeLevels.load());
            fprintf(o, "dropped island levels by the gap to the next level that stays below in their cell: none %ld, up to 0.5 yd %ld, 0.5 to 1.8 yd %ld, 1.8 to 5 yd %ld, more %ld; cells left without a level %ld\n",
                    gIslSt.below[0].load(), gIslSt.below[1].load(), gIslSt.below[2].load(), gIslSt.below[3].load(), gIslSt.below[4].load(), gIslSt.emptyCells.load());
        }
        fprintf(o, "verify levels %ld errors %ld max height error %.4f; pieces %ld errors %ld; portals %ld errors %ld; swim runs %ld errors %ld; tiles written %zu failed %ld\n",
                T.verifyLevels, T.verifyErrors, T.maxHeightErr, T.verifyPieces, T.verifyPieceErrors, T.verifyPortals, T.verifyPortalErrors,
                T.verifySwims, T.verifySwimErrors, index.size(), failed);
    }
    if (sf)
        fclose(sf);
    if (FILE* bf = fopen((P.reportDir + "/" + E.name + "-borders.tsv").c_str(), "w"))
    {
        static const char* kinds[5] = { "no-tile", "no-level", "mine-only", "theirs-no-level", "theirs-only" };
        // whether a tile (tix, tiz) has the server's .map file (terrain)
        auto hasMap = [&](int tix, int tiz) {
            char mp[64];
            snprintf(mp, sizeof(mp), "/%03d%02d%02d.map", E.map, 31 - tiz, 31 - tix);
            struct stat sb;
            return stat((E.mapsDir + mp).c_str(), &sb) == 0;
        };
        static const int ndx[4] = { -1, 0, 1, 0 }, ndz[4] = { 0, 1, 0, -1 };
        fprintf(bf, "tix\ttiz\tkind\tdir\tx\ty\tz\tother_z\tterrain\tmap_here\tmap_there\n");
        for (const Encoder::Border& b : E.borders)
            fprintf(bf, "%d\t%d\t%s\t%d\t%.2f\t%.2f\t%.2f\t%.2f\t%d\t%d\t%d\n", b.tix, b.tiz, kinds[b.kind], b.side,
                    (b.tiz * TILE_CELLS + b.j + 0.5) * CELL, (b.tix * TILE_CELLS + b.i + 0.5) * CELL, b.t, b.tb, b.ter,
                    hasMap(b.tix, b.tiz) ? 1 : 0, hasMap(b.tix + ndx[b.side], b.tiz + ndz[b.side]) ? 1 : 0);
        fclose(bf);
    }
    R.tiles = (long)list.size();
    R.written = (long)index.size();
    R.failed = failed;
    R.verifyErrors = T.verifyErrors + T.verifyPieceErrors + T.verifyPortalErrors + T.verifySwimErrors;
    R.borderIssues = (long)E.borders.size();
    R.bytes = T.fileBytes;
    R.offMeshLines = (long)E.offs.size();
    return failed == 0;
}
