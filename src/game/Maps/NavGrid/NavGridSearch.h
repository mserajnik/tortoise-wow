// The navigation grid's path search: locate a point as FindWalkPoly does, the components, the straight walk, the
// coarse search, the piece search inside the coarse corridor, the funnel and the points; the nearest reachable spot
// for an end the start cannot reach; the walk along a ray (wander points, walk-hit positions).
#pragma once
#include "NavGridMap.h"
#include <algorithm>
#include <chrono>

namespace NavGrid
{
struct V3
{
    float x, y, z;
};

struct Filter
{
    uint16_t include = NAV_GROUND | NAV_WATER | NAV_MAGMA | NAV_SLIME, exclude = 0;
    // every area allowed (a creature that walks and swims, without ExcludeSteepSlopes): no area lookups needed
    bool all() const { return (include & (NAV_GROUND | NAV_WATER | NAV_MAGMA | NAV_SLIME)) == (NAV_GROUND | NAV_WATER | NAV_MAGMA | NAV_SLIME) && !exclude; }
    bool allowed(uint8_t area) const
    {
        const uint16_t f = navFlags(area);
        return (f & include) && !(f & exclude);
    }
    bool groupAllowed(uint8_t g) const
    {
        static const uint8_t rep[7] = { 1, 3, 5, 6, 7, 8, 0 };
        return allowed(rep[g < 7 ? g : 6]);
    }
    // a piece's group set: some of its levels allowed
    bool maskAny(uint8_t mask) const
    {
        for (int g = 0; g < 7; ++g)
            if ((mask >> g & 1) && groupAllowed((uint8_t)g))
                return true;
        return false;
    }
};

// The node limits of one query. A creature's search is capped (Navigation.CreatureSearchLimit): its coarse search stops
// at the cap and no second search follows, so the path ends incomplete toward the target, as Detour's does at its node
// limit.
struct Limits
{
    int coarse = 16384;    // coarse nodes
    int pieces = 4096;     // pieces of a search without a coarse corridor
    int corridor = 65536;  // pieces of a search inside the coarse corridor
    int retry = 16384;     // pieces of the second, greedier search when the first ran out (0: none)
};

// The steps of a query whose time a query with timing on records (Searcher::timing).
enum QueryStep { T_LOCATE, T_NEAR, T_STRAIGHT, T_COARSE, T_PIECE, T_FUNNEL, T_EMIT, T_REPAIR, T_MAX };

struct SearchStats
{
    long losSteps = 0, losCalls = 0, pieceNodes = 0, pieceExpanded = 0, cellNodes = 0, cellExpanded = 0, repairs = 0;
    bool straight = false, pieceLimit = false, cellLimit = false, unreachable = false, retried = false, coarseFallback = false;
    long coarseExpanded = 0;
    bool coarseFound = false, coarseLimit = false, nearSearch = false, nearFound = false, nearRejected = false, truncated = false;
    bool pointsCut = false;
    int corridor = 0, corners = 0;
    long localRepairs = 0, nearCells = 0, links = 0;
    bool workLimited = false;  // the work limit stopped a step of the query
    bool workCut = false;      // the work limit cut the path's points
    bool memo = false;         // the result came from the memo of recent queries
    bool prefix = false;       // the path ends at an intermediate coarse node (prefixLength)
    long work = 0;             // the query's work, in units (Searcher::W_*)
    long ns[T_MAX] = {};       // time per step, with timing on
};

enum PathKind { PK_NORMAL = 1, PK_INCOMPLETE = 4, PK_NOPATH = 8 };

struct Loc
{
    int GX = 0, GZ = 0, k = -1;
    float X = 0, Z = 0;  // continuous cell coordinates of the point
    // a funnel corner lies on a portal: (GX, GZ, k) is the cell before it, where the walk arrives, and (dGX, dGZ, dk)
    // the linked cell beyond it, where the next walk starts; elsewhere both are the same
    int dGX = 0, dGZ = 0, dk = -1;
    bool jump = false;   // the segment that ends here is an off-mesh link or a swim crossing (no walk)
    bool swim = false;   // that jump is a swim crossing: the swimmer rises or sinks at its lower end
    bool ok() const { return k >= 0; }
    Loc depart() const
    {
        Loc l = *this;
        if (dk >= 0)
        {
            l.GX = dGX;
            l.GZ = dGZ;
            l.k = dk;
        }
        return l;
    }
};

// a hash table keyed by int64 whose clear is O(1) (generation stamps); it doubles when half full, so a search's table
// stays as small as its nodes need
struct StampMap
{
    std::vector<int64_t> keys;
    std::vector<int> vals;
    std::vector<uint32_t> stamp;
    uint32_t gen = 0;
    int shift = 0;
    size_t count = 0;
    void reset(size_t minSize)
    {
        count = 0;
        if (keys.size() < minSize)
        {
            size_t n = 1;
            while (n < minSize)
                n <<= 1;
            keys.assign(n, 0);
            vals.assign(n, -1);
            stamp.assign(n, 0);
            gen = 0;
            int b = 0;
            while ((1ull << b) < n)
                ++b;
            shift = 64 - b;
        }
        if (++gen == 0)
        {
            std::fill(stamp.begin(), stamp.end(), 0);
            gen = 1;
        }
    }
    size_t slot(int64_t key) const { return (size_t)(((uint64_t)key * 0x9E3779B97F4A7C15ull) >> shift); }
    int find(int64_t key) const
    {
        const size_t mask = keys.size() - 1;
        for (size_t h = slot(key); stamp[h] == gen; h = (h + 1) & mask)
            if (keys[h] == key)
                return vals[h];
        return -1;
    }
    void put(int64_t key, int v)
    {
        if ((count + 1) * 2 > keys.size())
            grow();
        ++count;
        const size_t mask = keys.size() - 1;
        size_t h = slot(key);
        while (stamp[h] == gen)
            h = (h + 1) & mask;
        stamp[h] = gen;
        keys[h] = key;
        vals[h] = v;
    }
    void grow()
    {
        std::vector<int64_t> k0;
        std::vector<int> v0;
        for (size_t h = 0; h < keys.size(); ++h)
            if (stamp[h] == gen)
            {
                k0.push_back(keys[h]);
                v0.push_back(vals[h]);
            }
        const size_t n = std::max<size_t>(keys.size() * 2, 16);
        keys.assign(n, 0);
        vals.assign(n, -1);
        stamp.assign(n, 0);
        gen = 1;
        int b = 0;
        while ((1ull << b) < n)
            ++b;
        shift = 64 - b;
        const size_t mask = n - 1;
        for (size_t i = 0; i < k0.size(); ++i)
        {
            size_t h = slot(k0[i]);
            while (stamp[h] == gen)
                h = (h + 1) & mask;
            stamp[h] = gen;
            keys[h] = k0[i];
            vals[h] = v0[i];
        }
    }
};

// One thread's search. It keeps its tables between queries; bind it to a map's view before each query.
class Searcher
{
public:
    // the radius round an unreachable end in which the nearest reachable spot is looked for, yd
    static constexpr float NEAR_RADIUS = 30.0f;
    // the way to the nearest reachable spot may be at most this factor times the straight distance to it plus
    // NEAR_EXTRA yd; a longer detour falls back to the search toward the end
    static constexpr float NEAR_FACTOR = 2.0f, NEAR_EXTRA = 20.0f;

    View* m = nullptr;
    Filter flt;
    // the filter's verdict (Filter::maskAny) for every set of piece groups, computed once per filter
    uint8_t maskTab_[128] = {};
    uint32_t maskTabFor_ = 0xffffffffu;
    bool maskOk(uint8_t mask)
    {
        const uint32_t f = (uint32_t)flt.include << 16 | flt.exclude;
        if (f != maskTabFor_)
        {
            for (int i = 0; i < 128; ++i)
                maskTab_[i] = flt.maskAny((uint8_t)i);
            maskTabFor_ = f;
        }
        return maskTab_[mask & 127];
    }
    Limits lim;
    float pointStep = 4.0f;       // yd between points along a segment
    // the query's options; prepare() keeps them
    uint16_t endInclude = 0;      // more areas the end may be located on (Detour's target flags)
    bool liveEnd = false;         // locate the end with the include flags only, as PathFinder does; an end the filter
                                  // excludes is then an end the start cannot reach
    bool liveStart = false;       // locate the start with the include flags only, as PathFinder does; a start on a level
                                  // the filter excludes then leaves its piece over the filter's levels, as Detour leaves
                                  // a start polygon the filter excludes (the piece's own cells stay open to the walk)
    bool useOffMesh = true;       // false: the off-mesh links (offmesh.txt, spawn exits) are not taken (the generator's report)
    bool cornersOnly = false;     // points at the corners only (PathFinder's straight path)
    int maxPoints = 0;            // longer steps so the points fit, then cut (0: no limit)
    float maxStep = 0;            // the longest step maxPoints may stretch to, yd; a path that needs more points is cut
                                  // at maxPoints and incomplete (0: no limit)
    // the length of coarse path the pieces are searched for, yd (0: all of it): a longer path ends at the coarse node
    // where the coarse path reaches this length and is incomplete, since its points could not reach further anyway
    // (somewhat more than maxPoints times maxStep)
    float prefixLength = 0;
    // when the coarse search runs out of nodes toward an end of the start's component, the node it got nearest the end
    // stands in for the end and the path ends there, incomplete, as Detour's partial path ends at its node nearest the
    // end (false: the piece searches toward the end follow, the whole one and the second, greedier one)
    bool coarsePartial = false;
    // the second, greedier piece search also after the coarse search ran out of nodes (false: the end lies beyond the
    // coarse search's reach, and the path ends at the piece nearest the end that the first piece search reached, as
    // Detour's partial path ends at its node nearest the end)
    bool coarseLimitRetry = true;
    // the share of the work limit the coarse search may take (0: all of it); beyond it the coarse search stops as at
    // its node limit, so the piece search toward its stand-in node keeps the rest
    float coarseWorkShare = 0;
    float maxLength = 0;          // the path is cut after this length along the ground, yd (0: no limit)
    float stepLimit = 0;          // the wander step rule: the largest rise onto a model level, yd (0: off)
    // piece limit of the search toward an end in another component when nothing of the start's lies near it: Detour's
    // node pool (MoveMap.cpp, 2,048), so the path makes about the progress toward the end that Detour's partial path
    // makes (256 left a unit a few yards from its start)
    int unreachableLimit = 2048;
    int cellLimit = 65536;
    // The work limit of the whole query, in work units (0: none). Every step counts its work against it: locating the
    // ends, the nearest reachable spot, the coarse search, the piece searches, the cell searches of a repair, the
    // funnel and the walks that place the points. A search step that reaches the limit stops as at its own limit (the
    // path then ends incomplete toward the end); placing the points may go on to 1.25 times the limit, beyond which
    // the path is cut there and incomplete. So a query's work is at most 1.25 times the limit plus one step's
    // largest unit, and its time at most that times the slowest unit's time.
    long workLimit = 0;
    bool timing = false;          // record the time of each step in st.ns
    // the work units (about 50 ns each, measured): an expansion of a coarse node or a piece (plus one per link it
    // reads), a cell expansion of the cell search, a cell walked, a cell examined when locating or looking for the
    // nearest reachable spot, a funnel portal, a point, a block decoded into the cache
    static constexpr long W_EXPAND = 2, W_LINK = 1, W_CELL = 8, W_STEP = 1, W_SCAN = 1, W_PORTAL = 1, W_POINT = 1, W_DECODE = 40;
    // the query's work so far, its blocks decoded included
    long workNow() const { return st.work + W_DECODE * (m->cache.decodes + m->cache.heightDecodes - decodes0_); }
    // the filter allows level k of cell r, or it lies in the start's piece the filter excludes (liveStart)
    bool allowedAt(CellRef& r, int k) const
    {
        return flt.allowed(m->area(r, k)) || (startExempt_ >= 0 && View::pieceKeyOf(r, k) == startExempt_);
    }
    bool allowedCell(int gx, int gz, int k) const
    {
        return flt.allowed(m->cellArea(gx, gz, k)) || (startExempt_ >= 0 && View::pieceKeyOf(m->cell(gx, gz), k) == startExempt_);
    }
    // the filter includes NAV_WATER: a swimmer, who takes the swim links
    bool swimOk() const { return (flt.include & NAV_WATER) != 0; }
    // the component table of the filter: without steep levels when it excludes them, with the swim links for a swimmer
    int compTab() const { return View::compTable((flt.exclude & NAV_STEEP_SLOPES) != 0, swimOk()); }
    bool overSearch() const { return workLimit > 0 && workNow() > workLimit; }
    bool overEmit() const { return workLimit > 0 && workNow() > workLimit + workLimit / 4; }
    // folds the blocks decoded so far into st.work
    void foldDecodes()
    {
        st.work = workNow();
        decodes0_ = m->cache.decodes + m->cache.heightDecodes;
    }

    SearchStats st;
    std::vector<V3> points;
    int kind = 0;
    float length = 0;
    float startDist = 0, endDist = 0;  // from the query's points to the levels located for them, yd
    long constructionErrors = 0;
    long localRepairs = 0, localRepairFails = 0;

    void bind(View& v) { m = &v; }
    // the query options back to their defaults
    void resetOptions()
    {
        flt = Filter();
        lim = Limits();
        pointStep = 4.0f;
        endInclude = 0;
        liveEnd = false;
        liveStart = false;
        useOffMesh = true;
        cornersOnly = false;
        maxPoints = 0;
        maxStep = 0;
        prefixLength = 0;
        coarsePartial = false;
        coarseLimitRetry = true;
        coarseWorkShare = 0;
        maxLength = 0;
        stepLimit = 0;
        unreachableLimit = 2048;
        cellLimit = 65536;
        workLimit = 0;
        timing = false;
    }

    // the time of one step, added to st.ns[step] when timing is on
    struct StepTimer
    {
        Searcher& s;
        QueryStep step;
        std::chrono::steady_clock::time_point t0;
        StepTimer(Searcher& se, QueryStep st_) : s(se), step(st_)
        {
            if (s.timing)
                t0 = std::chrono::steady_clock::now();
        }
        ~StepTimer()
        {
            if (s.timing)
                s.st.ns[step] += (long)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
        }
    };

    // ---------------------------------------------------------------- start and end
    // The level nearest to p within FindWalkPoly's box (5 yd across, zSearch up and down) that f allows (and of
    // component wantComp, when given); dist gets its distance.
    Loc locate(const V3& p, const Filter& f, float zSearch = 10.0f, uint32_t wantComp = NO_COMP, float* dist = nullptr)
    {
        const bool fAll = f.all();
        Loc best;
        const double X = p.y / CELL + GOFF, Z = p.x / CELL + GOFF;
        const int cx = (int)floor(X), cz = (int)floor(Z);
        const int R = (int)ceil(5.0 / CELL);
        float bd = 1e30f;
        float bt = 0;
        for (int r = 0; r <= R; ++r)
        {
            const float ringMin = (float)((r > 0 ? r - 1 : 0) * CELL);
            if (ringMin > bd)
                break;
            for (int dz = -r; dz <= r; ++dz)
                for (int dx = -r; dx <= r; ++dx)
                {
                    if (std::max(abs(dx), abs(dz)) != r)
                        continue;
                    const int gx = cx + dx, gz = cz + dz;
                    const double qx = std::min(std::max(X, (double)gx), gx + 1.0), qz = std::min(std::max(Z, (double)gz), gz + 1.0);
                    const float across = (float)(hypot(qx - X, qz - Z) * CELL);
                    if (across > bd || across > 5.0f)
                        continue;
                    st.work += W_SCAN;
                    CellRef c = m->cell(gx, gz);
                    if (!c.n)
                        continue;
                    for (int k = 0; k < c.n; ++k)
                    {
                        if (!fAll && !f.allowed(m->area(c, k)))
                            continue;
                        if (wantComp != NO_COMP && m->comp(c, k, compTab()) != wantComp)
                            continue;
                        const float t = m->height(gx, gz, c, k);
                        if (fabsf(t - p.z) > zSearch)
                            continue;
                        const float d = sqrtf(across * across + (t - p.z) * (t - p.z));
                        if (d < bd)
                        {
                            bd = d;
                            bt = t;
                            best.GX = gx;
                            best.GZ = gz;
                            best.k = k;
                        }
                    }
                }
        }
        if (best.k >= 0 && wantComp == NO_COMP && bt > p.z + 3.0f)
            best.k = -1;
        if (best.k >= 0)
        {
            best.X = (float)std::min(std::max(X, (double)best.GX + 0.01), best.GX + 0.99);
            best.Z = (float)std::min(std::max(Z, (double)best.GZ + 0.01), best.GZ + 0.99);
            if (dist)
                *dist = bd;
        }
        return best;
    }

    // The level of component want nearest to p (3D) within NEAR_RADIUS across, at any height, that the filter allows;
    // blocks whose pieces hold no level of the component are skipped whole.
    Loc nearestReachable(const V3& p, uint32_t want, int table)
    {
        Loc best;
        if (want == NO_COMP)
            return best;
        const bool fAll = flt.all();
        const double X = p.y / CELL + GOFF, Z = p.x / CELL + GOFF;
        if (X < 0 || Z < 0)
            return best;
        const int cbx = (int)floor(X) >> 4, cbz = (int)floor(Z) >> 4;
        const double blockYd = BLOCK * CELL;
        const int R = (int)ceil(NEAR_RADIUS / blockYd);
        float bd = 1e30f;
        bool stop = false;
        for (int r = 0; r <= R && !stop; ++r)
        {
            if (r > 0 && (r - 1) * blockYd > bd)
                break;
            for (int dz = -r; dz <= r && !stop; ++dz)
                for (int dx = -r; dx <= r; ++dx)
                {
                    if (std::max(abs(dx), abs(dz)) != r)
                        continue;
                    const int bx = cbx + dx, bz = cbz + dz;
                    if (bx < 0 || bz < 0)
                        continue;
                    if (overSearch())
                    {
                        // the work limit: the nearest spot found so far
                        st.workLimited = true;
                        stop = true;
                        break;
                    }
                    // the block's square, in cells
                    const double qx = std::min(std::max(X, (double)(bx * BLOCK)), (double)(bx * BLOCK + BLOCK)),
                                 qz = std::min(std::max(Z, (double)(bz * BLOCK)), (double)(bz * BLOCK + BLOCK));
                    const float bAcross = (float)(hypot(qx - X, qz - Z) * CELL);
                    if (bAcross > bd || bAcross > NEAR_RADIUS)
                        continue;
                    const TileB* t = m->map.tile(bx * BLOCK, bz * BLOCK);
                    if (!t)
                        continue;
                    const BlockEntry* be = t->entry((bx % BLOCKS) + (bz % BLOCKS) * BLOCKS);
                    st.work += W_SCAN;
                    if (!be || !blockHolds(t, be, want, table, st.work))
                        continue;
                    for (int j = 0; j < BLOCK; ++j)
                        for (int i = 0; i < BLOCK; ++i)
                        {
                            const int gx = bx * BLOCK + i, gz = bz * BLOCK + j;
                            const double cx = std::min(std::max(X, (double)gx), gx + 1.0), cz = std::min(std::max(Z, (double)gz), gz + 1.0);
                            const float across = (float)(hypot(cx - X, cz - Z) * CELL);
                            if (across > bd || across > NEAR_RADIUS)
                                continue;
                            st.work += W_SCAN;
                            st.nearCells++;
                            CellRef c = m->cell(gx, gz);
                            for (int k = 0; k < c.n; ++k)
                            {
                                if (m->comp(c, k, table) != want)
                                    continue;
                                if (!fAll && !flt.allowed(m->area(c, k)))
                                    continue;
                                const float h = m->height(gx, gz, c, k);
                                const float d = sqrtf(across * across + (h - p.z) * (h - p.z));
                                if (d < bd)
                                {
                                    bd = d;
                                    best.GX = gx;
                                    best.GZ = gz;
                                    best.k = k;
                                }
                            }
                        }
                }
        }
        if (best.k >= 0)
        {
            best.X = (float)std::min(std::max(X, (double)best.GX + 0.01), best.GX + 0.99);
            best.Z = (float)std::min(std::max(Z, (double)best.GZ + 0.01), best.GZ + 0.99);
        }
        return best;
    }

    // a block holds a level of component want: one of its pieces is of it
    static bool blockHolds(const TileB* t, const BlockEntry* be, uint32_t want, int table, long& work)
    {
        if (be->single())
            return View::compOfPiece(t, be->ref, table) == want;
        const uint8_t* L = t->lists + (be->ref & 0x7fffffff);
        uint16_t cnt;
        memcpy(&cnt, L, 2);
        const bool u16 = t->h.flags & 1;
        work += cnt;
        for (int i = 0; i < cnt; ++i)
        {
            uint32_t id;
            if (u16)
            {
                uint16_t v;
                memcpy(&v, L + 2 + 2 * i, 2);
                id = v;
            }
            else
                memcpy(&id, L + 2 + 4 * i, 4);
            if (id < t->h.nPieces && View::compOfPiece(t, id, table) == want)
                return true;
        }
        return false;
    }

    // ---------------------------------------------------------------- the straight walk
    struct Step
    {
        int GX, GZ, k;
        float t;  // the segment parameter where the walk enters the cell
    };
    // the wander step rule: entering level k of cell r (at gx, gz) from level pk of cell pr rises onto a model level
    // by more than stepLimit
    bool stepRefused(const CellRef& pr, int pgx, int pgz, int pk, CellRef& r, int gx, int gz, int k)
    {
        const uint8_t a = m->area(r, k);
        if (a != A_GROUND_MODEL && a != A_STEEP_MODEL)
            return false;
        return m->height(gx, gz, r, k) - m->height(pgx, pgz, pr, pk) > stepLimit;
    }
    float failT = 1.0f;  // the segment parameter of the crossing that stopped the last walk
    bool walk(const Loc& a, float X1, float Z1, int gx1, int gz1, int k1, std::vector<Step>* visited = nullptr, int* kEnd = nullptr)
    {
        st.losCalls++;
        failT = 1.0f;
        int gx = a.GX, gz = a.GZ, k = a.k;
        CellRef cur = m->cell(gx, gz);
        if (visited)
            visited->push_back({ gx, gz, k, 0.0f });
        const double dx = X1 - a.X, dz = Z1 - a.Z;
        const int sx = dx > 0 ? 1 : -1, sz = dz > 0 ? 1 : -1;
        const double tdx = dx != 0 ? fabs(1.0 / dx) : 1e30, tdz = dz != 0 ? fabs(1.0 / dz) : 1e30;
        double tx = dx != 0 ? (sx > 0 ? (gx + 1 - a.X) : (a.X - gx)) * tdx : 1e30;
        double tz = dz != 0 ? (sz > 0 ? (gz + 1 - a.Z) : (a.Z - gz)) * tdz : 1e30;
        const int dirX = sx > 0 ? 2 : 0, dirZ = sz > 0 ? 1 : 3;
        const int maxSteps = abs(gx1 - gx) + abs(gz1 - gz) + 2;
        for (int s = 0; s < maxSteps && (gx != gx1 || gz != gz1); ++s)
        {
            st.losSteps++;
            st.work += W_STEP;
            if (overEmit())
            {
                // the work limit's hard end: the walk stops as if blocked
                st.workLimited = true;
                failT = 0.0f;
                return false;
            }
            const double eps = 1e-9;
            int nk;
            double tEnter;
            CellRef nref;
            const int pgx = gx, pgz = gz;
            if (tx < tz - eps)
            {
                tEnter = tx;
                nref = m->cell(gx + sx, gz);
                nk = View::linkRef(cur, k, dirX, nref);
                gx += sx;
                tx += tdx;
            }
            else if (tz < tx - eps)
            {
                tEnter = tz;
                nref = m->cell(gx, gz + sz);
                nk = View::linkRef(cur, k, dirZ, nref);
                gz += sz;
                tz += tdz;
            }
            else
            {
                tEnter = tx;
                CellRef rx = m->cell(gx + sx, gz), rz = m->cell(gx, gz + sz);
                nref = m->cell(gx + sx, gz + sz);
                const int a1 = View::linkRef(cur, k, dirX, rx);
                const int a2 = a1 >= 0 ? View::linkRef(rx, a1, dirZ, nref) : -1;
                const int b1 = View::linkRef(cur, k, dirZ, rz);
                const int b2 = b1 >= 0 ? View::linkRef(rz, b1, dirX, nref) : -1;
                if (a2 < 0 || a2 != b2)
                {
                    failT = (float)tEnter;
                    return false;
                }
                if (!fltAll && (!allowedAt(rx, a1) || !allowedAt(rz, b1)))
                {
                    failT = (float)tEnter;
                    return false;
                }
                if (stepLimit > 0 && (stepRefused(cur, gx, gz, k, rx, gx + sx, gz, a1) || stepRefused(cur, gx, gz, k, rz, gx, gz + sz, b1) ||
                                      stepRefused(rx, gx + sx, gz, a1, nref, gx + sx, gz + sz, a2) ||
                                      stepRefused(rz, gx, gz + sz, b1, nref, gx + sx, gz + sz, a2)))
                {
                    failT = (float)tEnter;
                    return false;
                }
                nk = a2;
                gx += sx;
                gz += sz;
                tx += tdx;
                tz += tdz;
            }
            if (nk < 0)
            {
                failT = (float)tEnter;
                return false;
            }
            if (stepLimit > 0 && (gx == pgx || gz == pgz) && stepRefused(cur, pgx, pgz, k, nref, gx, gz, nk))
            {
                failT = (float)tEnter;
                return false;
            }
            k = nk;
            cur = nref;
            if (!fltAll && !allowedAt(cur, k))
            {
                failT = (float)tEnter;
                return false;
            }
            if (visited)
                visited->push_back({ gx, gz, k, (float)tEnter });
        }
        if (gx != gx1 || gz != gz1)
            return false;
        if (kEnd)
            *kEnd = k;
        if (!(k1 < 0 || k == k1))
            return false;
        return true;
    }

    // ---------------------------------------------------------------- the ray
    // From p in the direction (wx, wy) (world, unit) for dist yd, walks the grid under the filter until blocked (a
    // missing link, a corner the strict rule refuses, a level the filter excludes or, with the wander step rule, a step
    // onto a model), then stops 0.5 yd before the block. Every cell the walk passes is linked and allowed. Returns
    // false when p has no level (locate's filter: startFilter); out gets the point at the level's feet height,
    // *blocked whether the walk stopped early, line (when given) a point every pointStep yd from the start to out.
    // zSearch: how far up and down the start's level is looked for.
    bool ray(const V3& p, const Filter& startFilter, float wx, float wy, float dist, V3& out, bool* blocked = nullptr, std::vector<V3>* line = nullptr,
             float zSearch = 10.0f)
    {
        fltAll = flt.all();
        st = SearchStats();
        startExempt_ = -1;
        m->beginQuery();
        decodes0_ = m->cache.decodes + m->cache.heightDecodes;
        const Loc a = locate(p, startFilter, zSearch);
        if (!a.ok() || dist <= 0)
        {
            foldDecodes();
            m->endQuery();
            return false;
        }
        const float X1 = a.X + wy * dist / (float)CELL, Z1 = a.Z + wx * dist / (float)CELL;
        std::vector<Step> v;
        const bool full = walk(a, X1, Z1, (int)floorf(X1), (int)floorf(Z1), -1, &v);
        float t = full ? 1.0f : failT;
        if (!full)
            t = std::max(0.0f, t - 0.5f / dist);
        // the cell at t: the last step entered at or before t
        size_t i = 0;
        while (i + 1 < v.size() && v[i + 1].t <= t)
            ++i;
        const float X = a.X + (X1 - a.X) * t, Z = a.Z + (Z1 - a.Z) * t;
        CellRef c = m->cell(v[i].GX, v[i].GZ);
        out = V3{ (float)((Z - GOFF) * CELL), (float)((X - GOFF) * CELL), m->height(v[i].GX, v[i].GZ, c, v[i].k) };
        if (blocked)
            *blocked = !full;
        if (line)
        {
            line->clear();
            const float len = dist * t;
            const int n = std::max(1, (int)ceil(len / pointStep));
            size_t si = 0;
            for (int q = 0; q <= n; ++q)
            {
                const float f = t * q / n;
                while (si + 1 < v.size() && v[si + 1].t <= f)
                    ++si;
                const float px = a.X + (X1 - a.X) * f, pz = a.Z + (Z1 - a.Z) * f;
                line->push_back({ (float)((pz - GOFF) * CELL), (float)((px - GOFF) * CELL), m->height(v[si].GX, v[si].GZ, v[si].k) });
            }
        }
        foldDecodes();
        m->endQuery();
        return true;
    }

    // ---------------------------------------------------------------- piece graph
    struct PNode
    {
        int64_t key;         // the piece
        float X, Z;          // entry point
        float g, f;
        int parent;
        float pa[2], pb[2];  // the portal crossed to come here (on the boundary, narrowed by half a cell)
        int dir;             // direction of that crossing
        int ca[2], cb[2];    // the cells of this piece at the portal's two ends
        bool closed;
        bool viaOff;         // entered by an off-mesh link or a swim run from (oa) to (ob)
        bool viaSwim;        // entered by a swim run: the levels of oa and ob are found when the path uses it (-1 here)
        int oa[3], ob[3];    // GX, GZ, level
    };
    std::vector<PNode> pn;
    StampMap pmap;
    std::vector<std::pair<float, int>> heap;

    // the point on segment a-b (axis-parallel) on the shortest way from p to goal
    static void portalPoint(const float* a, const float* b, float px, float pz, float gx, float gz, float& ox, float& oz)
    {
        if (a[0] == b[0])
        {
            const float x = a[0];
            const float zlo = std::min(a[1], b[1]), zhi = std::max(a[1], b[1]);
            float gxx = gx;
            if ((px - x) * (gx - x) > 0)
                gxx = 2 * x - gx;
            const float z = fabsf(gxx - px) < 1e-6f ? pz : pz + (gz - pz) * (x - px) / (gxx - px);
            ox = x;
            oz = std::min(std::max(z, zlo), zhi);
        }
        else
        {
            const float z = a[1];
            const float xlo = std::min(a[0], b[0]), xhi = std::max(a[0], b[0]);
            float gzz = gz;
            if ((pz - z) * (gz - z) > 0)
                gzz = 2 * z - gz;
            const float x = fabsf(gzz - pz) < 1e-6f ? px : px + (gx - px) * (z - pz) / (gzz - pz);
            oz = z;
            ox = std::min(std::max(x, xlo), xhi);
        }
    }

    // the open lists' order (a min-heap on f); a function object, so the heap operations inline the comparison
    struct HeapLess
    {
        bool operator()(const std::pair<float, int>& a, const std::pair<float, int>& b) const { return a.first > b.first; }
    };
    void heapPush(float f, int i)
    {
        heap.push_back({ f, i });
        std::push_heap(heap.begin(), heap.end(), HeapLess());
    }
    int heapPop()
    {
        std::pop_heap(heap.begin(), heap.end(), HeapLess());
        const int i = heap.back().second;
        heap.pop_back();
        return i;
    }

    int pieceSearch(const Loc& s, const Loc& eLoc, bool& found)
    {
        // the point the search aims at: the end, or the entry point of the intermediate coarse node
        Loc e = eLoc;
        if (midCoarse_ >= 0)
        {
            e.X = midX_;
            e.Z = midZ_;
        }
        pn.clear();
        heap.clear();
        pmap.reset(8192);
        const CellRef cs = m->cell(s.GX, s.GZ), ce = m->cell(e.GX, e.GZ);
        const int64_t ekey = View::pieceKeyOf(ce, e.k);
        // toward an intermediate coarse node (prefixLength): any of its pieces ends the search, aimed at its entry
        const bool toMid = midCoarse_ >= 0;
        PNode n0{};
        n0.key = View::pieceKeyOf(cs, s.k);
        n0.X = s.X;
        n0.Z = s.Z;
        n0.f = hypotf(e.X - s.X, e.Z - s.Z);
        n0.parent = -1;
        n0.dir = -1;
        pn.push_back(n0);
        pmap.put(n0.key, 0);
        heapPush(n0.f, 0);
        int bestH = 0;
        float bestHv = n0.f;
        found = false;
        const MapData& md = m->map;
        while (!heap.empty())
        {
            const int ci = heapPop();
            if (pn[ci].closed)
                continue;
            if (overSearch())
            {
                st.workLimited = true;
                st.pieceLimit = true;
                break;
            }
            pn[ci].closed = true;
            st.pieceExpanded++;
            st.work += W_EXPAND;
            if (toMid ? m->map.coarseOf(pn[ci].key) == midCoarse_ : pn[ci].key == ekey)
            {
                found = true;
                return ci;
            }
            const PNode cur = pn[ci];
            const bool swim = swimOk();
            md.nodeLinks(cur.key, [&](const NodeLink& l) {
                // a filter that does not swim skips the swim runs unread, so its search and its work are as without them
                if (l.kind == LK_SWIM && !swim)
                    return;
                st.work += W_LINK;
                st.links++;
                // a piece already expanded is never entered again: skip it before its lookups
                const int known = pmap.find(l.key);
                if (known >= 0 && pn[known].closed)
                    return;
                if (!fltAll && !maskOk(md.pieceGroup(l.key)))
                    return;
                if (useAllowed && allowed.find(md.coarseOf(l.key)) < 0)
                    return;
                if (l.kind == 1 && !useOffMesh)
                    return;
                if (l.kind == 1)
                {
                    // an off-mesh link: to its start, across, entered at its end
                    const float ax = l.off->aGX + 0.5f, az = l.off->aGZ + 0.5f, bx = l.off->bGX + 0.5f, bz = l.off->bGZ + 0.5f;
                    const float g = cur.g + hypotf(ax - cur.X, az - cur.Z) + hypotf(bx - ax, bz - az);
                    int ni = known;
                    if (ni >= 0)
                    {
                        if (pn[ni].closed || g >= pn[ni].g)
                            return;
                    }
                    else
                    {
                        if ((int)pn.size() >= limitNow)
                        {
                            st.pieceLimit = true;
                            return;
                        }
                        ni = (int)pn.size();
                        PNode nn{};
                        nn.key = l.key;
                        pn.push_back(nn);
                        pmap.put(l.key, ni);
                        st.pieceNodes++;
                    }
                    PNode& N = pn[ni];
                    N.X = bx;
                    N.Z = bz;
                    N.g = g;
                    const float h = hypotf(e.X - bx, e.Z - bz);
                    N.f = g + hWeight * h;
                    N.parent = ci;
                    N.viaOff = true;
                    N.viaSwim = false;
                    N.oa[0] = l.off->aGX; N.oa[1] = l.off->aGZ; N.oa[2] = l.off->ak;
                    N.ob[0] = l.off->bGX; N.ob[1] = l.off->bGZ; N.ob[2] = l.off->bk;
                    N.ca[0] = N.cb[0] = l.off->bGX;
                    N.ca[1] = N.cb[1] = l.off->bGZ;
                    if (h < bestHv)
                    {
                        bestHv = h;
                        bestH = ni;
                    }
                    heapPush(N.f, ni);
                    return;
                }
                float pa[2], pb[2];
                int ca[2], cb[2];
                // the cells beyond the boundary, in the piece entered
                const int across = (l.dir == 2 || l.dir == 1) ? l.line : l.line - 1;
                if (l.orient == 0)
                {
                    pa[0] = pb[0] = (float)l.line;
                    pa[1] = l.lo + 0.5f;
                    pb[1] = l.hi + 0.5f;
                    ca[0] = cb[0] = across;
                    ca[1] = l.lo;
                    cb[1] = l.hi;
                }
                else
                {
                    pa[1] = pb[1] = (float)l.line;
                    pa[0] = l.lo + 0.5f;
                    pb[0] = l.hi + 0.5f;
                    ca[1] = cb[1] = across;
                    ca[0] = l.lo;
                    cb[0] = l.hi;
                }
                float px, pz;
                portalPoint(pa, pb, cur.X, cur.Z, e.X, e.Z, px, pz);
                float g = cur.g + hypotf(px - cur.X, pz - cur.Z);
                // a swim run: crossed between the cell before it and the cell across at the portal point, as an
                // off-mesh link between the two cells' centres (the swimmer rises or sinks there); entered at the cell
                // across
                int sa[2] = { 0, 0 }, sb[2] = { 0, 0 };
                if (l.kind == LK_SWIM)
                {
                    // the cell next to the line on this side, and the cell gap cells beyond it
                    if (l.orient == 0)
                    {
                        sa[0] = (l.dir == 2) ? l.line - 1 : l.line;
                        sa[1] = std::min(std::max((int)floorf(pz), l.lo), l.hi);
                        sb[0] = sa[0] + dirX(l.dir) * l.gap;
                        sb[1] = sa[1];
                    }
                    else
                    {
                        sa[1] = (l.dir == 1) ? l.line - 1 : l.line;
                        sa[0] = std::min(std::max((int)floorf(px), l.lo), l.hi);
                        sb[1] = sa[1] + dirZ(l.dir) * l.gap;
                        sb[0] = sa[0];
                    }
                    px = sb[0] + 0.5f;
                    pz = sb[1] + 0.5f;
                    g = cur.g + hypotf(sa[0] + 0.5f - cur.X, sa[1] + 0.5f - cur.Z) + (float)l.gap;
                }
                const int64_t key = l.key;
                int ni = known;
                if (ni >= 0)
                {
                    if (pn[ni].closed || g >= pn[ni].g)
                        return;
                }
                else
                {
                    if ((int)pn.size() >= limitNow)
                    {
                        st.pieceLimit = true;
                        return;
                    }
                    ni = (int)pn.size();
                    PNode nn{};
                    nn.key = key;
                    pn.push_back(nn);
                    pmap.put(key, ni);
                    st.pieceNodes++;
                }
                PNode& N = pn[ni];
                N.X = px;
                N.Z = pz;
                N.g = g;
                const float h = hypotf(e.X - px, e.Z - pz);
                N.f = g + hWeight * h;
                N.parent = ci;
                N.viaOff = l.kind == LK_SWIM;
                N.viaSwim = l.kind == LK_SWIM;
                if (N.viaSwim)
                {
                    N.oa[0] = sa[0]; N.oa[1] = sa[1]; N.oa[2] = -1;
                    N.ob[0] = sb[0]; N.ob[1] = sb[1]; N.ob[2] = -1;
                    ca[0] = cb[0] = sb[0];
                    ca[1] = cb[1] = sb[1];
                }
                N.dir = l.dir;
                N.pa[0] = pa[0]; N.pa[1] = pa[1];
                N.pb[0] = pb[0]; N.pb[1] = pb[1];
                N.ca[0] = ca[0]; N.ca[1] = ca[1];
                N.cb[0] = cb[0]; N.cb[1] = cb[1];
                if (h < bestHv)
                {
                    bestHv = h;
                    bestH = ni;
                }
                heapPush(N.f, ni);
            });
        }
        return bestH;
    }

    // ---------------------------------------------------------------- the coarse level
    StampMap allowed, cmapC;
    struct CoNode
    {
        int64_t key;
        float X, Z, g;
        int parent;
        bool closed;
    };
    std::vector<CoNode> co;
    std::vector<std::pair<float, int>> cheap;

    // A* over the coarse nodes from the start's to the end's, each node entered on the longest crossing run to it at
    // the point on the shortest way to the end; fills allowed with the nodes of the path and their neighbours (at most
    // 1,500); false when the end's node is not reached
    bool coarseSearch(const Loc& s, const Loc& e, int64_t cs, int64_t ce)
    {
        co.clear();
        cheap.clear();
        cmapC.reset((size_t)lim.coarse * 4);
        co.push_back({ cs, s.X, s.Z, 0, -1, false });
        cmapC.put(cs, 0);
        auto push = [&](float f, int i) {
            cheap.push_back({ f, i });
            std::push_heap(cheap.begin(), cheap.end(), HeapLess());
        };
        push(hypotf(e.X - s.X, e.Z - s.Z), 0);
        int goal = -1;
        int nearest = 0;  // the expanded node nearest the end
        float nearestD = hypotf(e.X - s.X, e.Z - s.Z);
        const MapData& md = m->map;
        while (!cheap.empty())
        {
            std::pop_heap(cheap.begin(), cheap.end(), HeapLess());
            const int ci = cheap.back().second;
            cheap.pop_back();
            if (co[ci].closed)
                continue;
            if (overSearch() || (coarseWorkShare > 0 && workLimit > 0 && workNow() > (long)(coarseWorkShare * workLimit)))
            {
                st.workLimited = true;
                st.coarseLimit = true;
                break;
            }
            co[ci].closed = true;
            st.coarseExpanded++;
            st.work += W_EXPAND;
            {
                const float d = hypotf(e.X - co[ci].X, e.Z - co[ci].Z);
                if (d < nearestD)
                {
                    nearestD = d;
                    nearest = ci;
                }
            }
            if (co[ci].key == ce)
            {
                goal = ci;
                break;
            }
            const CoNode cur = co[ci];
            md.coarseLinks(cur.key, [&](int64_t nk, const NodeLink& l) {
                if (l.kind == LK_SWIM && !swimOk())
                    return;
                st.work += W_LINK;
                st.links++;
                // a node already expanded is never entered again: skip it before its lookups
                const int known = cmapC.find(nk);
                if (known >= 0 && co[known].closed)
                    return;
                const CoarseRec* r = md.coarseRec(nk);
                if (!r || (!fltAll && !maskOk(r->group)))
                    return;
                float nx, nz;
                if (l.kind == 1 && !useOffMesh)
                    return;
                if (l.kind == 0 || l.kind == LK_SWIM)
                {
                    float pa[2], pb[2];
                    if (l.orient == 0)
                    {
                        pa[0] = pb[0] = (float)l.line;
                        pa[1] = l.lo + 0.5f;
                        pb[1] = l.hi + 0.5f;
                    }
                    else
                    {
                        pa[1] = pb[1] = (float)l.line;
                        pa[0] = l.lo + 0.5f;
                        pb[0] = l.hi + 0.5f;
                    }
                    portalPoint(pa, pb, cur.X, cur.Z, e.X, e.Z, nx, nz);
                }
                else
                {
                    nx = (float)(((nk >> 40) & 63) * TILE_CELLS + r->cx) + 0.5f;
                    nz = (float)(((nk >> 32) & 255) * TILE_CELLS + r->cz) + 0.5f;
                }
                const float g = cur.g + hypotf(nx - cur.X, nz - cur.Z);
                int ni = known;
                if (ni >= 0)
                {
                    if (co[ni].closed || g >= co[ni].g)
                        return;
                    co[ni].g = g;
                    co[ni].X = nx;
                    co[ni].Z = nz;
                    co[ni].parent = ci;
                }
                else
                {
                    if ((int)co.size() >= lim.coarse)
                    {
                        st.coarseLimit = true;
                        return;
                    }
                    ni = (int)co.size();
                    co.push_back({ nk, nx, nz, g, ci, false });
                    cmapC.put(nk, ni);
                }
                push(g + COARSE_WEIGHT * hypotf(e.X - nx, e.Z - nz), ni);
            });
        }
        midCoarse_ = -1;
        if (goal < 0)
        {
            // out of coarse nodes (coarsePartial): the node nearest the end stands in for it
            if (!(coarsePartial && st.coarseLimit && nearest > 0))
                return false;
            goal = nearest;
            midCoarse_ = co[goal].key;
        }
        else
            st.coarseFound = true;
        if (prefixLength > 0)
        {
            // the node where the coarse path reaches prefixLength ends the corridor
            std::vector<int> chain;
            for (int i = goal; i >= 0; i = co[i].parent)
                chain.push_back(i);
            const float limitCells = prefixLength / (float)CELL;
            float acc = 0;
            for (size_t q = chain.size() - 1; q > 0; --q)
            {
                const CoNode& a = co[chain[q]];
                const CoNode& b = co[chain[q - 1]];
                acc += hypotf(b.X - a.X, b.Z - a.Z);
                if (acc >= limitCells && q - 1 > 0)
                {
                    goal = chain[q - 1];
                    midCoarse_ = co[goal].key;
                    break;
                }
            }
        }
        if (midCoarse_ >= 0)
        {
            midX_ = co[goal].X;
            midZ_ = co[goal].Z;
        }
        allowed.reset(4096);
        int na = 0;
        for (int i = goal; i >= 0; i = co[i].parent)
        {
            if (allowed.find(co[i].key) < 0)
                allowed.put(co[i].key, na++);
            md.coarseLinks(co[i].key, [&](int64_t nk, const NodeLink& l) {
                if (l.kind == LK_SWIM && !swimOk())
                    return;
                st.work += W_LINK;
                if (allowed.find(nk) < 0 && na < 1500)
                    allowed.put(nk, na++);
            });
        }
        return true;
    }

    // the level of piece key in cell (gx, gz), or -1
    int levelOfPiece(int gx, int gz, int64_t key)
    {
        const CellRef c = m->cell(gx, gz);
        if (!c.be)
            return -1;
        for (int k = 0; k < c.n; ++k)
            if (View::pieceKeyOf(c, k) == key)
                return k;
        return -1;
    }

    // ---------------------------------------------------------------- cell A* (corridor-bounded, box-bounded or free)
    struct CNode
    {
        int GX, GZ, k;
        float g;
        int parent;
        bool closed;
    };
    std::vector<CNode> cn;
    StampMap cmap;
    std::vector<int64_t> corrKeys;  // sorted piece keys of the corridor

    static int64_t ckey(int GX, int GZ, int k) { return ((int64_t)GX << 30) | ((int64_t)GZ << 8) | k; }

    // a box the cell search stays in (a local repair, a wander path), or none
    bool boxOn = false;
    int bx0 = 0, bz0 = 0, bx1 = 0, bz1 = 0;
    bool inCorridor(int GX, int GZ, int k)
    {
        if (boxOn && (GX < bx0 || GX > bx1 || GZ < bz0 || GZ > bz1))
            return false;
        if (corrKeys.empty())
            return true;
        const CellRef c = m->cell(GX, GZ);
        return std::binary_search(corrKeys.begin(), corrKeys.end(), View::pieceKeyOf(c, k));
    }

    bool cellSearch(const Loc& a, const Loc& b, std::vector<Step>& out)
    {
        cn.clear();
        heap.clear();
        cmap.reset((size_t)cellLimit * 4);
        auto hfun = [&](int gx, int gz) {
            const float dx = fabsf((float)(gx - b.GX)), dz = fabsf((float)(gz - b.GZ));
            return std::max(dx, dz) + 0.41421356f * std::min(dx, dz);
        };
        cn.push_back({ a.GX, a.GZ, a.k, 0, -1, false });
        cmap.put(ckey(a.GX, a.GZ, a.k), 0);
        heapPush(hfun(a.GX, a.GZ), 0);
        int best = 0;
        float bestH = hfun(a.GX, a.GZ);
        int goal = -1;
        while (!heap.empty())
        {
            const int ci = heapPop();
            if (cn[ci].closed)
                continue;
            if (overSearch())
            {
                st.workLimited = true;
                st.cellLimit = true;
                break;
            }
            cn[ci].closed = true;
            st.cellExpanded++;
            st.work += W_CELL;
            const CNode cur = cn[ci];
            if (cur.GX == b.GX && cur.GZ == b.GZ && cur.k == b.k)
            {
                goal = ci;
                break;
            }
            int orth[4];
            for (int dir = 0; dir < 4; ++dir)
                orth[dir] = m->link(cur.GX, cur.GZ, cur.k, dir);
            for (int d8 = 0; d8 < 8; ++d8)
            {
                int nx, nz, nk;
                float cost;
                if (d8 < 4)
                {
                    nk = orth[d8];
                    if (nk < 0)
                        continue;
                    nx = cur.GX + dX(d8);
                    nz = cur.GZ + dZ(d8);
                    cost = 1.0f;
                    if (stepLimit > 0)
                    {
                        CellRef pr = m->cell(cur.GX, cur.GZ), r = m->cell(nx, nz);
                        if (stepRefused(pr, cur.GX, cur.GZ, cur.k, r, nx, nz, nk))
                            continue;
                    }
                }
                else
                {
                    static const int dxs[4] = { 2, 2, 0, 0 }, dzs[4] = { 1, 3, 1, 3 };
                    const int ddx = dxs[d8 - 4], ddz = dzs[d8 - 4];
                    if (orth[ddx] < 0 || orth[ddz] < 0)
                        continue;
                    const int a2 = m->link(cur.GX + dX(ddx), cur.GZ, orth[ddx], ddz);
                    const int b2 = m->link(cur.GX, cur.GZ + dZ(ddz), orth[ddz], ddx);
                    if (a2 < 0 || a2 != b2)
                        continue;
                    if (!allowedCell(cur.GX + dX(ddx), cur.GZ, orth[ddx]) || !allowedCell(cur.GX, cur.GZ + dZ(ddz), orth[ddz]))
                        continue;
                    nx = cur.GX + dX(ddx);
                    nz = cur.GZ + dZ(ddz);
                    nk = a2;
                    cost = 1.41421356f;
                    if (stepLimit > 0)
                    {
                        CellRef pr = m->cell(cur.GX, cur.GZ), rx = m->cell(cur.GX + dX(ddx), cur.GZ), rz = m->cell(cur.GX, cur.GZ + dZ(ddz)),
                                r = m->cell(nx, nz);
                        if (stepRefused(pr, cur.GX, cur.GZ, cur.k, rx, cur.GX + dX(ddx), cur.GZ, orth[ddx]) ||
                            stepRefused(pr, cur.GX, cur.GZ, cur.k, rz, cur.GX, cur.GZ + dZ(ddz), orth[ddz]) ||
                            stepRefused(rx, cur.GX + dX(ddx), cur.GZ, orth[ddx], r, nx, nz, nk) ||
                            stepRefused(rz, cur.GX, cur.GZ + dZ(ddz), orth[ddz], r, nx, nz, nk))
                            continue;
                    }
                }
                if (!allowedCell(nx, nz, nk))
                    continue;
                if (!inCorridor(nx, nz, nk))
                    continue;
                const float g = cur.g + cost;
                const int64_t key = ckey(nx, nz, nk);
                int ni = cmap.find(key);
                if (ni >= 0)
                {
                    if (cn[ni].closed || g >= cn[ni].g)
                        continue;
                    cn[ni].g = g;
                    cn[ni].parent = ci;
                }
                else
                {
                    if ((int)cn.size() >= cellLimit)
                    {
                        st.cellLimit = true;
                        continue;
                    }
                    ni = (int)cn.size();
                    cn.push_back({ nx, nz, nk, g, ci, false });
                    cmap.put(key, ni);
                    st.cellNodes++;
                }
                const float h = hfun(nx, nz);
                if (h < bestH)
                {
                    bestH = h;
                    best = ni;
                }
                heapPush(g + h, ni);
            }
        }
        const int end = goal >= 0 ? goal : best;
        out.clear();
        for (int i = end; i >= 0; i = cn[i].parent)
            out.push_back({ cn[i].GX, cn[i].GZ, cn[i].k, 0.0f });
        std::reverse(out.begin(), out.end());
        return goal >= 0;
    }

    // pulls a cell path straight: from each corner, the farthest later cell it sees (galloping, then halving)
    void pull(const Loc& a, const std::vector<Step>& cells, const Loc& b, bool bExact, std::vector<Loc>& corners)
    {
        corners.clear();
        corners.push_back(a);
        const size_t n = cells.size();
        if (n <= 1)
        {
            if (bExact && (b.GX != a.GX || b.GZ != a.GZ || b.X != a.X || b.Z != a.Z))
                corners.push_back(b);
            return;
        }
        auto target = [&](size_t i) {
            if (i == n - 1 && bExact)
                return b;
            Loc l;
            l.GX = cells[i].GX;
            l.GZ = cells[i].GZ;
            l.k = cells[i].k;
            l.X = cells[i].GX + 0.5f;
            l.Z = cells[i].GZ + 0.5f;
            return l;
        };
        size_t anchor = 0;
        Loc cur = a;
        while (anchor < n - 1)
        {
            auto sees = [&](size_t j) {
                const Loc t = target(j);
                return walk(cur, t.X, t.Z, t.GX, t.GZ, t.k);
            };
            size_t ok = anchor + 1, fail = n;
            size_t step = 2;
            while (true)
            {
                const size_t j = std::min(n - 1, anchor + step);
                if (j <= ok)
                    break;
                if (sees(j))
                {
                    ok = j;
                    if (j == n - 1)
                        break;
                    step *= 2;
                }
                else
                {
                    fail = j;
                    break;
                }
            }
            while (fail < n && fail - ok > 1)
            {
                const size_t mid = (ok + fail) / 2;
                if (sees(mid))
                    ok = mid;
                else
                    fail = mid;
            }
            cur = target(ok);
            corners.push_back(cur);
            anchor = ok;
        }
    }

    // the funnel over the corridor's portals from a to b; corners with their cell and level
    bool funnel(const Loc& a, const Loc& b, const std::vector<int>& path, std::vector<Loc>& corners)
    {
        struct Portal
        {
            float lx, lz, rx, rz;
            int lgx, lgz, rgx, rgz;  // the cells of the piece entered at the two ends
            int slgx, slgz, srgx, srgz;
            int64_t q, sq;           // the nodes entered and left (levels found when the corner is used)
        };
        std::vector<Portal> P;
        st.work += W_PORTAL * (long)path.size();
        for (size_t i = 1; i < path.size(); ++i)
        {
            const PNode& N = pn[path[i]];
            const float* p1 = N.pa;
            const float* p2 = N.pb;
            bool p1left;
            switch (N.dir)
            {
            case 2: p1left = p1[1] > p2[1]; break;   // +x: left is +z
            case 0: p1left = p1[1] < p2[1]; break;   // -x: left is -z
            case 1: p1left = p1[0] < p2[0]; break;   // +z: left is -x
            default: p1left = p1[0] > p2[0]; break;  // -z: left is +x
            }
            const float* L = p1left ? p1 : p2;
            const float* R = p1left ? p2 : p1;
            const int* cL = p1left ? N.ca : N.cb;
            const int* cR = p1left ? N.cb : N.ca;
            Portal p;
            p.lx = L[0]; p.lz = L[1]; p.rx = R[0]; p.rz = R[1];
            p.lgx = cL[0]; p.lgz = cL[1];
            p.rgx = cR[0]; p.rgz = cR[1];
            // the cells on the near side of the boundary
            const int bx = N.dir == 2 ? -1 : N.dir == 0 ? 1 : 0, bz = N.dir == 1 ? -1 : N.dir == 3 ? 1 : 0;
            p.slgx = p.lgx + bx; p.slgz = p.lgz + bz;
            p.srgx = p.rgx + bx; p.srgz = p.rgz + bz;
            p.q = N.key;
            p.sq = pn[path[i - 1]].key;
            P.push_back(p);
        }
        Portal last;
        last.lx = last.rx = b.X;
        last.lz = last.rz = b.Z;
        last.lgx = last.rgx = last.slgx = last.srgx = b.GX;
        last.lgz = last.rgz = last.slgz = last.srgz = b.GZ;
        last.q = last.sq = -1;
        P.push_back(last);
        auto cross = [](float ax, float az, float bx, float bz, float cx, float cz) {
            return (bx - ax) * (cz - az) - (bz - az) * (cx - ax);  // > 0: c left of a->b
        };
        corners.clear();
        corners.push_back(a);
        float apx = a.X, apz = a.Z, lx = a.X, lz = a.Z, rx = a.X, rz = a.Z;
        int apexI = -1, leftI = -1, rightI = -1;
        const int np = (int)P.size();
        auto cornerOf = [&](int i, bool left) {
            Loc c;
            const Portal& p = P[i];
            c.X = left ? p.lx : p.rx;
            c.Z = left ? p.lz : p.rz;
            c.GX = left ? p.slgx : p.srgx;
            c.GZ = left ? p.slgz : p.srgz;
            c.dGX = left ? p.lgx : p.rgx;
            c.dGZ = left ? p.lgz : p.rgz;
            if (p.q < 0)
            {
                c.k = c.dk = b.k;
                return c;
            }
            c.k = levelOfPiece(c.GX, c.GZ, p.sq);
            c.dk = levelOfPiece(c.dGX, c.dGZ, p.q);
            return c;
        };
        for (int i = 0; i < np; ++i)
        {
            const Portal& p = P[i];
            if (cross(apx, apz, rx, rz, p.rx, p.rz) >= 0)
            {
                if ((apx == rx && apz == rz) || cross(apx, apz, lx, lz, p.rx, p.rz) < 0)
                {
                    rx = p.rx; rz = p.rz; rightI = i;
                }
                else
                {
                    corners.push_back(cornerOf(leftI, true));
                    apx = lx; apz = lz; apexI = leftI;
                    rx = lx = apx; rz = lz = apz;
                    leftI = rightI = apexI;
                    i = apexI;
                    continue;
                }
            }
            if (cross(apx, apz, lx, lz, p.lx, p.lz) <= 0)
            {
                if ((apx == lx && apz == lz) || cross(apx, apz, rx, rz, p.lx, p.lz) > 0)
                {
                    lx = p.lx; lz = p.lz; leftI = i;
                }
                else
                {
                    corners.push_back(cornerOf(rightI, false));
                    apx = rx; apz = rz; apexI = rightI;
                    rx = lx = apx; rz = lz = apz;
                    leftI = rightI = apexI;
                    i = apexI;
                    continue;
                }
            }
        }
        // a funnel that turned at the end itself already holds it as its last corner
        if (corners.size() > 1 && corners.back().X == b.X && corners.back().Z == b.Z)
            corners.back() = b;
        else
            corners.push_back(b);
        for (const Loc& c : corners)
            if (c.k < 0 || (c.dGX != 0 && c.dk < 0))
                return false;
        return true;
    }

    // ---------------------------------------------------------------- points
    float emitted = 0;   // length of the points emitted so far, along the ground, yd
    float cornerLength = 0;  // the whole path's length along the ground before any cut, yd
    float stepNow = 4;   // the step of this query (pointStep, longer when maxPoints asks)
    bool cut = false;    // maxLength or maxPoints ended the points
    void push(float X, float Z, float h)
    {
        st.work += W_POINT;
        const V3 p{ (float)((Z - GOFF) * CELL), (float)((X - GOFF) * CELL), h };
        if (!points.empty())
            emitted += hypotf(p.x - points.back().x, p.y - points.back().y);
        points.push_back(p);
    }
    // the points of a walked segment a-b: every stepNow yd (only b with cornersOnly), heights from the walked cells
    void addPoints(const std::vector<Step>& cells, const Loc& a, const Loc& b, bool first)
    {
        const float segLen = hypotf(b.X - a.X, b.Z - a.Z) * (float)CELL;
        const int n = cornersOnly ? 1 : std::max(1, (int)ceil(segLen / stepNow));
        // with a length limit, the fraction of the segment where the path ends
        float fEnd = 1.0f;
        if (maxLength > 0 && segLen > 0 && emitted + segLen > maxLength)
            fEnd = std::max(0.0f, (maxLength - emitted) / segLen);
        size_t si = 0;
        for (int i = first ? 0 : 1; i <= n; ++i)
        {
            float f = (float)i / n;
            const bool last = f >= fEnd;
            if (last)
                f = fEnd;
            while (si + 1 < cells.size() && cells[si + 1].t <= f)
                ++si;
            const Step& s = cells[si];
            if (maxPoints > 0 && (int)points.size() >= maxPoints)
            {
                cut = true;
                st.pointsCut = true;
                return;
            }
            push(a.X + (b.X - a.X) * f, a.Z + (b.Z - a.Z) * f, m->height(s.GX, s.GZ, s.k));
            if (last && fEnd < 1.0f)
            {
                cut = true;
                return;
            }
        }
    }

    bool emitCorners(const std::vector<Loc>& corners)
    {
        // longer steps when the points would not fit (as PathFinder's dense path does)
        stepNow = pointStep;
        float total = 0;
        int need = 1;
        for (size_t i = 1; i < corners.size(); ++i)
        {
            const float l = hypotf(corners[i].X - corners[i - 1].X, corners[i].Z - corners[i - 1].Z) * (float)CELL;
            total += l;
            need += corners[i].jump ? (corners[i].swim ? 2 : 1) : std::max(1, (int)ceil(l / pointStep));
        }
        cornerLength = total;
        if (maxPoints > 0 && !cornersOnly && need > maxPoints)
        {
            stepNow = std::max(pointStep, total / (float)std::max(1, maxPoints - (int)corners.size() - 1));
            if (maxStep > 0)
                stepNow = std::min(stepNow, std::max(pointStep, maxStep));
        }
        std::vector<Step> cells;
        for (size_t i = 1; i < corners.size() && !cut; ++i)
        {
            if (overEmit())
            {
                // the work limit: the path ends at the points placed so far
                st.workCut = true;
                cut = true;
                break;
            }
            cells.clear();
            const Loc from = corners[i - 1].depart();
            if (corners[i].jump)
            {
                // an off-mesh link: its two ends, no walk
                if (i == 1)
                    push(from.X, from.Z, m->height(from.GX, from.GZ, from.k));
                if (maxPoints > 0 && (int)points.size() + (corners[i].swim ? 1 : 0) >= maxPoints)
                {
                    cut = true;
                    st.pointsCut = true;
                    break;
                }
                const float hb = m->height(corners[i].GX, corners[i].GZ, corners[i].k);
                if (corners[i].swim && fabsf(hb - m->height(from.GX, from.GZ, from.k)) >= 0.05f)
                {
                    // a swim crossing: rise at its start to the higher end's height, or cross at the start's height and
                    // sink at its end, so the segment runs through the water above whatever lies between
                    const float ha = m->height(from.GX, from.GZ, from.k);
                    if (hb > ha)
                        push(from.X, from.Z, hb);
                    else
                        push(corners[i].X, corners[i].Z, ha);
                }
                push(corners[i].X, corners[i].Z, hb);
                if (maxLength > 0 && emitted >= maxLength)
                    cut = true;
                continue;
            }
            if (!walk(from, corners[i].X, corners[i].Z, corners[i].GX, corners[i].GZ, corners[i].k, &cells))
            {
                if (overEmit())
                {
                    st.workCut = true;
                    cut = true;
                    break;
                }
                // only a restricted filter can stop a funnel segment (a piece holding levels it excludes): repair the
                // segment alone with a cell search in a box around it, pulled straight
                if (fltAll || !localRepair(from, corners[i], i == 1))
                    return false;
                continue;
            }
            addPoints(cells, from, corners[i], i == 1);
        }
        return true;
    }

    bool localRepair(const Loc& a, const Loc& b, bool first)
    {
        ++localRepairs;
        st.localRepairs++;
        const int M = (int)(16.0 / CELL);
        boxOn = true;
        bx0 = std::min(a.GX, b.GX) - M;
        bx1 = std::max(a.GX, b.GX) + M;
        bz0 = std::min(a.GZ, b.GZ) - M;
        bz1 = std::max(a.GZ, b.GZ) + M;
        std::vector<int64_t> savedCorr;
        savedCorr.swap(corrKeys);
        std::vector<Step> cells;
        const int lim0 = cellLimit;
        cellLimit = 20000;
        const bool reached = cellSearch(a, b, cells);
        cellLimit = lim0;
        boxOn = false;
        savedCorr.swap(corrKeys);
        if (!reached)
        {
            ++localRepairFails;
            return false;
        }
        std::vector<Loc> cs;
        pull(a, cells, b, true, cs);
        std::vector<Step> w;
        for (size_t i = 1; i < cs.size() && !cut; ++i)
        {
            w.clear();
            if (!walk(cs[i - 1], cs[i].X, cs[i].Z, cs[i].GX, cs[i].GZ, cs[i].k, &w))
            {
                if (overEmit())
                {
                    st.workCut = true;
                    cut = true;
                    return true;
                }
                return false;
            }
            addPoints(w, cs[i - 1], cs[i], first && i == 1);
        }
        return true;
    }

    // ---------------------------------------------------------------- the query
    // Locates the start and the end; false when either has no level (Detour's start or end polygon missing). The
    // query's options (filter, limits, points) must be set before.
    bool prepare(const V3& from, const V3& to)
    {
        st = SearchStats();
        limitNow = lim.pieces;
        fltAll = flt.all();
        points.clear();
        kind = PK_NOPATH;
        length = 0;
        emitted = 0;
        cut = false;
        startDist = endDist = 0;
        to_ = to;
        m->beginQuery();
        decodes0_ = m->cache.decodes + m->cache.heightDecodes;
        StepTimer tm(*this, T_LOCATE);
        startExempt_ = -1;
        if (liveStart)
        {
            Filter sf;
            sf.include = flt.include;
            sf.exclude = 0;
            s_ = locate(from, sf, 10.0f, NO_COMP, &startDist);
        }
        else
            s_ = locate(from, flt, 10.0f, NO_COMP, &startDist);
        if (liveEnd)
        {
            Filter ef;
            ef.include = flt.include | endInclude;
            ef.exclude = 0;
            e_ = locate(to, ef, 10.0f, NO_COMP, &endDist);
        }
        else
            e_ = locate(to, flt, 10.0f, NO_COMP, &endDist);
        return s_.ok() && e_.ok();
    }
    const Loc& start() const { return s_; }
    const Loc& end() const { return e_; }
    // a located point in world coordinates at its level's feet height
    V3 pointOf(const Loc& l) { return V3{ (float)((l.Z - GOFF) * CELL), (float)((l.X - GOFF) * CELL), m->height(l.GX, l.GZ, l.k) }; }

    // The path between the located start and end: kind PK_NORMAL when it reaches the end, PK_INCOMPLETE when the end
    // is out of reach (the path then ends at the nearest reachable spot, or where a limit stopped the search).
    void run()
    {
        Loc s = s_, e = e_;
        kind = PK_NORMAL;
        bool nearSpot = false;
        CellRef csr = m->cell(s.GX, s.GZ);
        // with a filter that excludes steep levels, the components without them; for a swimmer, the components with
        // the swim links
        const int table = compTab();
        uint32_t cs = m->comp(csr, s.k, table);
        CellRef cer = m->cell(e.GX, e.GZ);
        uint32_t ce = m->comp(cer, e.k, table);
        // an end the filter excludes (located with the include flags only) is out of reach
        if (liveEnd && !fltAll && !flt.allowed(m->area(cer, e.k)))
            ce = NO_COMP;
        // a start on a level the filter excludes (liveStart): its piece leads to the components of the pieces it links
        // that the filter allows
        std::vector<uint32_t> startComps(1, cs);
        if (!fltAll && !flt.allowed(m->area(csr, s.k)))
        {
            startExempt_ = View::pieceKeyOf(csr, s.k);
            startComps.clear();
            const MapData& md = m->map;
            md.nodeLinks(startExempt_, [&](const NodeLink& l) {
                if (l.kind == LK_SWIM && !swimOk())
                    return;
                st.work += W_LINK;
                if ((l.kind == 1 && !useOffMesh) || !maskOk(md.pieceGroup(l.key)))
                    return;
                const TileB* t = md.tileAt((int)(l.key >> 40) & 63, (int)(l.key >> 32) & 255);
                const uint32_t c = t ? View::compOfPiece(t, (uint32_t)(l.key & 0xffffffff), table) : NO_COMP;
                if (c != NO_COMP && std::find(startComps.begin(), startComps.end(), c) == startComps.end())
                    startComps.push_back(c);
            });
            cs = startComps.empty() ? NO_COMP : startComps[0];
        }
        bool reach = false;
        for (uint32_t c : startComps)
            if (View::reaches(csr, c, ce, table))
            {
                reach = true;
                cs = c;
                break;
            }
        // (without the off-mesh links the components, which count them, say nothing: the search's limits decide)
        if (useOffMesh && !reach)
        {
            st.unreachable = true;
            kind = PK_INCOMPLETE;
            StepTimer tm(*this, T_NEAR);
            // the nearest reachable spot of any of the start's components
            Loc e2;
            float bestD = 1e30f;
            for (uint32_t c : startComps)
            {
                float d = 1e30f;
                Loc q = locate(to_, flt, 10.0f, c, &d);
                if (!q.ok())
                {
                    st.nearSearch = true;
                    q = nearestReachable(to_, c, table);
                    if (q.ok())
                    {
                        const V3 qp = pointOf(q);
                        d = sqrtf((qp.x - to_.x) * (qp.x - to_.x) + (qp.y - to_.y) * (qp.y - to_.y) + (qp.z - to_.z) * (qp.z - to_.z));
                    }
                }
                if (q.ok() && d < bestD)
                {
                    bestD = d;
                    e2 = q;
                }
            }
            if (st.nearSearch)
                st.nearFound = e2.ok();
            if (e2.ok())
            {
                e = e2;
                nearSpot = true;
            }
            else
                limitNow = unreachableLimit;
        }
        searchTo(s, e);
        if (nearSpot)
        {
            // the way to the nearest reachable spot: complete and without a long detour, else the search toward the
            // end itself with the small limit
            const float straight = hypotf(e.X - s.X, e.Z - s.Z) * (float)CELL;
            // (when the work limit stopped the way there, its points stand: there is no work left for another search)
            // (nor when the way there is only searched for its first prefixLength yd: it leads there)
            if ((!reachedGoal || cornerLength > NEAR_FACTOR * straight + NEAR_EXTRA) && !(overSearch() && points.size() >= 2) && !st.prefix)
            {
                st.nearRejected = true;
                points.clear();
                emitted = 0;
                cut = false;
                kind = PK_INCOMPLETE;
                limitNow = unreachableLimit;
                searchTo(s, e_);
            }
        }
        finish();
    }

    // the path from s to e (straight, or through the coarse corridor and the pieces); sets reachedGoal, and kind to
    // PK_INCOMPLETE when it does not reach e
    bool reachedGoal = false;
    void searchTo(const Loc& s, const Loc& e)
    {
        reachedGoal = false;
        std::vector<Step> cells;
        bool straightOk;
        {
            StepTimer tm(*this, T_STRAIGHT);
            straightOk = walk(s, e.X, e.Z, e.GX, e.GZ, e.k, &cells);
        }
        if (straightOk)
        {
            StepTimer tm(*this, T_EMIT);
            st.straight = true;
            stepNow = pointStep;
            cornerLength = hypotf(e.X - s.X, e.Z - s.Z) * (float)CELL;
            addPoints(cells, s, e, true);
            reachedGoal = true;
            return;
        }
        if (overEmit())
        {
            // the work limit ended the straight walk (a walk longer than the limit allows): no path
            kind = PK_INCOMPLETE;
            return;
        }
        if (stepLimit > 0)
        {
            // the wander step rule: a cell search in a box round the start and the end that keeps the rule
            reachedGoal = wanderPath(s, e);
            return;
        }
        bool found;
        int last;
        midCoarse_ = -1;
        {
            const CellRef cs0 = m->cell(s.GX, s.GZ), ce0 = m->cell(e.GX, e.GZ);
            const int64_t ks = m->map.coarseOf(View::pieceKeyOf(cs0, s.k)), ke = m->map.coarseOf(View::pieceKeyOf(ce0, e.k));
            {
                StepTimer tm(*this, T_COARSE);
                useAllowed = ks != ke && !st.unreachable && coarseSearch(s, e, ks, ke);
            }
            StepTimer tm(*this, T_PIECE);
            // inside the coarse corridor the search is bounded by the corridor's pieces, not by the piece limit
            const int l0 = limitNow;
            if (useAllowed)
                limitNow = lim.corridor;
            last = pieceSearch(s, e, found);
            limitNow = l0;
            // (when the work limit stopped the corridor's search, its best node stands)
            if (useAllowed && !found && !overSearch())
            {
                // the corridor of the coarse level did not hold the way (a filter, or a coarse node joined only
                // through another cluster): the whole search
                st.coarseFallback = true;
                useAllowed = false;
                st.pieceLimit = false;
                midCoarse_ = -1;
                last = pieceSearch(s, e, found);
            }
            useAllowed = false;
        }
        if (!found && st.pieceLimit && !st.unreachable && lim.retry > 0 && !st.coarseFound && (coarseLimitRetry || !st.coarseLimit) &&
            !overSearch())
        {
            StepTimer tm(*this, T_PIECE);
            // the end is in the start's component, so a path exists: search again, greedier and further (the bound
            // of this second search is lim.retry nodes)
            const float w0 = hWeight;
            const int l0 = limitNow;
            hWeight = RETRY_WEIGHT;
            limitNow = lim.retry;
            st.retried = true;
            last = pieceSearch(s, e, found);
            hWeight = w0;
            limitNow = l0;
        }
        std::vector<int> path;
        for (int i = last; i >= 0; i = pn[i].parent)
            path.push_back(i);
        std::reverse(path.begin(), path.end());
        st.corridor = (int)path.size();
        // a path to the intermediate coarse node ends where the search entered it, incomplete
        const bool viaMid = found && midCoarse_ >= 0;
        if (viaMid)
            st.prefix = true;
        Loc goal = e;
        if (!found || viaMid)
        {
            kind = PK_INCOMPLETE;
            const PNode& N = pn[last];
            // the centre of the cell of the piece where the search entered it
            int gx = (int)floorf(N.X), gz = (int)floorf(N.Z);
            if (N.parent >= 0)
            {
                if (N.dir == 0 || N.dir == 2)
                    gx = N.ca[0];
                else
                    gz = N.ca[1];
            }
            goal.GX = gx;
            goal.GZ = gz;
            goal.X = gx + 0.5f;
            goal.Z = gz + 0.5f;
            goal.k = levelOfPiece(goal.GX, goal.GZ, N.key);
        }
        std::vector<Loc> corners;
        bool fok = true;
        {
            StepTimer tm(*this, T_FUNNEL);
            std::vector<int> seg;
            std::vector<Loc> part;
            Loc segStart = s;
            for (size_t i = 0; i < path.size() && fok; ++i)
            {
                const PNode& N = pn[path[i]];
                if (i > 0 && N.viaOff)
                {
                    Loc a;
                    a.GX = N.oa[0]; a.GZ = N.oa[1]; a.k = N.oa[2];
                    // a swim run: the levels of the two pieces in the cells it was crossed between
                    if (N.viaSwim)
                        a.k = levelOfPiece(a.GX, a.GZ, pn[path[i - 1]].key);
                    a.X = a.GX + 0.5f; a.Z = a.GZ + 0.5f;
                    if (a.k < 0)
                    {
                        fok = false;
                        break;
                    }
                    fok = funnel(segStart, a, seg, part);
                    corners.insert(corners.end(), corners.empty() ? part.begin() : part.begin() + 1, part.end());
                    Loc b;
                    b.GX = N.ob[0]; b.GZ = N.ob[1]; b.k = N.ob[2];
                    if (N.viaSwim)
                        b.k = levelOfPiece(b.GX, b.GZ, N.key);
                    if (b.k < 0)
                    {
                        fok = false;
                        break;
                    }
                    b.X = b.GX + 0.5f; b.Z = b.GZ + 0.5f;
                    b.jump = true;
                    b.swim = N.viaSwim;
                    corners.push_back(b);
                    b.jump = false;
                    b.swim = false;
                    segStart = b;
                    seg.clear();
                }
                seg.push_back(path[i]);
            }
            if (fok)
            {
                fok = funnel(segStart, goal, seg, part);
                corners.insert(corners.end(), corners.empty() ? part.begin() : part.begin() + 1, part.end());
            }
        }
        if (fok)
        {
            st.corners = (int)corners.size();
            StepTimer tm(*this, T_EMIT);
            if (emitCorners(corners))
            {
                reachedGoal = found && !viaMid && !st.workCut;
                return;
            }
        }
        if (overSearch() && points.size() >= 2)
        {
            // the work limit leaves no room for the repair: the path ends at the points placed so far
            st.workCut = true;
            cut = true;
            return;
        }
        // by construction not reached: count it, then the cell A* in the corridor
        StepTimer tm(*this, T_REPAIR);
        ++constructionErrors;
        st.repairs++;
        points.clear();
        emitted = 0;
        cut = false;
        corrKeys.clear();
        for (int i : path)
            corrKeys.push_back(pn[i].key);
        std::sort(corrKeys.begin(), corrKeys.end());
        const bool reached = cellSearch(s, goal, cells);
        corrKeys.clear();
        if (!reached)
            kind = PK_INCOMPLETE;
        pull(s, cells, goal, reached, corners);
        emitCorners(corners);
        reachedGoal = found && !viaMid && reached;
    }

    // a path under the wander step rule that the straight walk did not give: a cell search in a box of 8 yd round the
    // start and the end, pulled straight; incomplete toward the end when the box holds no way
    bool wanderPath(const Loc& s, const Loc& e)
    {
        const int M = (int)(8.0 / CELL);
        boxOn = true;
        bx0 = std::min(s.GX, e.GX) - M;
        bx1 = std::max(s.GX, e.GX) + M;
        bz0 = std::min(s.GZ, e.GZ) - M;
        bz1 = std::max(s.GZ, e.GZ) + M;
        corrKeys.clear();
        std::vector<Step> cells;
        const int lim0 = cellLimit;
        cellLimit = 20000;
        const bool reached = cellSearch(s, e, cells);
        cellLimit = lim0;
        boxOn = false;
        if (!reached)
            kind = PK_INCOMPLETE;
        std::vector<Loc> corners;
        pull(s, cells, e, reached, corners);
        emitCorners(corners);
        return reached;
    }

    // prepare and run; false when the start or the end has no level (kind PK_NOPATH)
    bool find(const V3& from, const V3& to)
    {
        bool ok;
        if (!memoLookup(from, to, ok))
        {
            ok = prepare(from, to);
            if (ok)
                run();
            memoStore(ok);
        }
        m->endQuery();
        return ok;
    }

    // ---------------------------------------------------------------- the memo of recent queries
    // A query's result is a function of the grid and of its inputs alone (the start, the end and every option), so a
    // query repeated with the same inputs gets the stored result of the first. memoSize slots per searcher, one slot per
    // hash of the inputs. A result the work limit stopped is stored too: where the limit stops depends a little on the
    // decode cache (a decoded block counts as work), so a repeat may have stopped a few nodes earlier or later, but the
    // stored result is one the search gives for these inputs, and searching again would cost the whole limit at every
    // repeat (a bot that asks for an unreachable end again and again).
    int memoSize = 0;
    long memoHits = 0;
    struct MemoKey
    {
        uint32_t uid;
        float from[3], to[3];
        uint16_t include, exclude, endInclude;
        uint8_t liveEnd, liveStart, useOffMesh, cornersOnly;
        int maxPoints, unreachableLimit, cellLimit, coarse, pieces, corridor, retry;
        float maxLength, stepLimit, pointStep, maxStep, prefixLength;
        uint8_t coarsePartial, coarseLimitRetry;
        float coarseWorkShare;
        long workLimit;
    };
    struct MemoSlot
    {
        bool used = false, prepared = false, reached = false;
        MemoKey key;
        Loc s, e;
        float startDist = 0, endDist = 0, length = 0;
        int kind = 0;
        std::vector<V3> points;
        SearchStats st;
    };
    std::vector<MemoSlot> memo;
    MemoKey memoKey_{};
    size_t memoSlot_ = 0;

    // true with the stored result in place (and the query begun) when the same inputs were searched before
    bool memoLookup(const V3& from, const V3& to, bool& prepared)
    {
        if (memoSize <= 0)
            return false;
        if ((int)memo.size() != memoSize)
            memo.assign((size_t)memoSize, MemoSlot());
        MemoKey& k = memoKey_;
        memset(&k, 0, sizeof(k));
        k.uid = m->map.uid;
        k.from[0] = from.x; k.from[1] = from.y; k.from[2] = from.z;
        k.to[0] = to.x; k.to[1] = to.y; k.to[2] = to.z;
        k.include = flt.include; k.exclude = flt.exclude; k.endInclude = endInclude;
        k.liveEnd = liveEnd; k.liveStart = liveStart; k.useOffMesh = useOffMesh; k.cornersOnly = cornersOnly;
        k.maxPoints = maxPoints; k.unreachableLimit = unreachableLimit; k.cellLimit = cellLimit;
        k.coarse = lim.coarse; k.pieces = lim.pieces; k.corridor = lim.corridor; k.retry = lim.retry;
        k.maxLength = maxLength; k.stepLimit = stepLimit; k.pointStep = pointStep; k.maxStep = maxStep; k.prefixLength = prefixLength; k.coarsePartial = coarsePartial;
        k.coarseLimitRetry = coarseLimitRetry;
        k.coarseWorkShare = coarseWorkShare;
        k.workLimit = workLimit;
        uint64_t h = 1469598103934665603ull;
        const uint8_t* b = (const uint8_t*)&k;
        for (size_t i = 0; i < sizeof(k); ++i)
            h = (h ^ b[i]) * 1099511628211ull;
        memoSlot_ = (size_t)(h % (uint64_t)memo.size());
        MemoSlot& sl = memo[memoSlot_];
        if (!sl.used || memcmp(&sl.key, &k, sizeof(k)))
            return false;
        m->beginQuery();
        decodes0_ = m->cache.decodes + m->cache.heightDecodes;
        s_ = sl.s;
        e_ = sl.e;
        startDist = sl.startDist;
        endDist = sl.endDist;
        length = sl.length;
        kind = sl.kind;
        points = sl.points;
        st = sl.st;
        reachedGoal = sl.reached;
        prepared = sl.prepared;
        st.memo = true;
        ++memoHits;
        return true;
    }
    // stores the query just searched (memoLookup computed its key)
    void memoStore(bool prepared)
    {
        if (memoSize <= 0 || (int)memo.size() != memoSize)
            return;
        MemoSlot& sl = memo[memoSlot_];
        sl.used = true;
        sl.key = memoKey_;
        sl.prepared = prepared;
        sl.reached = reachedGoal;
        sl.s = s_;
        sl.e = e_;
        sl.startDist = startDist;
        sl.endDist = endDist;
        sl.length = length;
        sl.kind = kind;
        sl.points = points;
        sl.st = st;
    }

    void finish()
    {
        foldDecodes();
        if (cut)
            st.truncated = true;
        if (st.workCut || (st.workLimited && kind == PK_NORMAL && !reachedGoal))
            kind = PK_INCOMPLETE;
        length = 0;
        for (size_t i = 1; i < points.size(); ++i)
        {
            const V3 &a = points[i - 1], &b = points[i];
            length += sqrtf((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        }
    }

private:
    static constexpr float COARSE_WEIGHT = 1.0f;  // the coarse search's heuristic weight (owner, 2026-12-02)
    static constexpr float RETRY_WEIGHT = 2.0f;
    float hWeight = 1.0f;   // the piece search's heuristic weight (the second search raises it)
    int limitNow = 4096;
    long decodes0_ = 0;  // the cache's decodes when the query began
    int64_t midCoarse_ = -1;     // the intermediate coarse node the corridor ends at (prefixLength), else -1
    float midX_ = 0, midZ_ = 0;  // where the coarse search entered it
    int64_t startExempt_ = -1;  // the start's piece when the filter excludes it (liveStart), else -1
    bool fltAll = true;
    bool useAllowed = false;
    Loc s_, e_;
    V3 to_{};
};
}
