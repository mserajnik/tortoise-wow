// The navigation grid's path search: locate a point as FindWalkPoly does, the components, the straight walk, the
// coarse search, the piece search inside the coarse corridor, the funnel and the points; the wander point.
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
    // a piece's group set: some of its levels allowed / all of them
    bool maskAny(uint8_t mask) const
    {
        for (int g = 0; g < 7; ++g)
            if ((mask >> g & 1) && groupAllowed((uint8_t)g))
                return true;
        return false;
    }
    bool maskAll(uint8_t mask) const
    {
        for (int g = 0; g < 7; ++g)
            if ((mask >> g & 1) && !groupAllowed((uint8_t)g))
                return false;
        return true;
    }
};

struct SearchStats
{
    long expUniform = 0;
    long losSteps = 0, losCalls = 0, pieceNodes = 0, pieceExpanded = 0, cellNodes = 0, cellExpanded = 0, repairs = 0;
    bool straight = false, pieceLimit = false, cellLimit = false, unreachable = false, retried = false, coarseFallback = false;
    long coarseExpanded = 0;
    bool coarseFound = false;
    int corridor = 0, corners = 0;
};

enum PathKind { PK_NORMAL = 1, PK_INCOMPLETE = 4, PK_NOPATH = 8 };

struct Loc
{
    int GX = 0, GZ = 0, k = -1;
    float X = 0, Z = 0;  // continuous cell coordinates of the point
    // a funnel corner lies on a portal: (GX, GZ, k) is the cell before it, where the walk arrives, and (dGX, dGZ, dk)
    // the linked cell beyond it, where the next walk starts; elsewhere both are the same
    int dGX = 0, dGZ = 0, dk = -1;
    bool jump = false;   // the segment that ends here is an off-mesh link (no walk)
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

// a hash table keyed by int64 whose clear is O(1) (generation stamps)
struct StampMap
{
    std::vector<int64_t> keys;
    std::vector<int> vals;
    std::vector<uint32_t> stamp;
    uint32_t gen = 0;
    int shift = 0;
    void reset(size_t minSize)
    {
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
        const size_t mask = keys.size() - 1;
        size_t h = slot(key);
        while (stamp[h] == gen)
            h = (h + 1) & mask;
        stamp[h] = gen;
        keys[h] = key;
        vals[h] = v;
    }
};

class Searcher
{
public:
    MapB& m;
    Filter flt;
    int mode = 0;
    int pieceLimit = 4096;
    float hWeight = 1.0f;     // heuristic weight of the node search (1: admissible)
    int unreachableLimit = 256; // node limit when the end lies in another component and nothing of the start's is near it
    int cellLimit = 65536;
    float pointStep = 4.0f;  // yd
    SearchStats st;
    std::vector<V3> points;
    int kind = 0;
    float length = 0;
    long constructionErrors = 0;
    int limitNow = 4096;
    int retryLimit = 16384;
    float retryWeight = 2.0f;
    bool fltAll = true;
    // diagnostics of the last walk that did not arrive
    int failGX = 0, failGZ = 0, failK = 0, failDir = 0, failWhy = 0;
    float failT = 1.0f;  // the segment parameter of the crossing that stopped the walk
    std::vector<Loc> lastCorners;
    // time per phase over all queries (ns): locate, straight walk, piece search, funnel, emit (walks and points)
    double tLocate = 0, tStraight = 0, tPiece = 0, tFunnel = 0, tEmit = 0;
    static double nowNs() { return (double)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

    explicit Searcher(MapB& mb) : m(mb) {}

    // ---------------------------------------------------------------- start and end
    Loc locate(const V3& p, float zSearch = 10.0f, uint32_t wantComp = 0xffffffff)
    {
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
                    CellRef c = m.cell(gx, gz);
                    if (!c.n)
                        continue;
                    for (int k = 0; k < c.n; ++k)
                    {
                        if (!fltAll && !flt.allowed(m.area(c, k)))
                            continue;
                        if (wantComp != 0xffffffff &&
                            ((flt.exclude & NAV_STEEP_SLOPES) ? m.comp2(c, k) : m.comp(c, k)) != wantComp)
                            continue;
                        const float t = m.height(gx, gz, c, k);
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
        if (best.k >= 0 && wantComp == 0xffffffff && bt > p.z + 3.0f)
            best.k = -1;
        if (best.k >= 0)
        {
            best.X = (float)std::min(std::max(X, (double)best.GX + 0.01), best.GX + 0.99);
            best.Z = (float)std::min(std::max(Z, (double)best.GZ + 0.01), best.GZ + 0.99);
        }
        return best;
    }

    // ---------------------------------------------------------------- the straight walk
    struct Step
    {
        int GX, GZ, k;
        float t;  // the segment parameter where the walk enters the cell
    };
    bool walk(const Loc& a, float X1, float Z1, int gx1, int gz1, int k1, std::vector<Step>* visited = nullptr, int* kEnd = nullptr)
    {
        st.losCalls++;
        failT = 1.0f;
        int gx = a.GX, gz = a.GZ, k = a.k;
        CellRef cur = m.cell(gx, gz);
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
            const double eps = 1e-9;
            int nk;
            double tEnter;
            CellRef nref;
            if (tx < tz - eps)
            {
                tEnter = tx;
                nref = m.cell(gx + sx, gz);
                nk = MapB::linkRef(cur, k, dirX, nref);
                gx += sx;
                tx += tdx;
            }
            else if (tz < tx - eps)
            {
                tEnter = tz;
                nref = m.cell(gx, gz + sz);
                nk = MapB::linkRef(cur, k, dirZ, nref);
                gz += sz;
                tz += tdz;
            }
            else
            {
                tEnter = tx;
                CellRef rx = m.cell(gx + sx, gz), rz = m.cell(gx, gz + sz);
                nref = m.cell(gx + sx, gz + sz);
                const int a1 = MapB::linkRef(cur, k, dirX, rx);
                const int a2 = a1 >= 0 ? MapB::linkRef(rx, a1, dirZ, nref) : -1;
                const int b1 = MapB::linkRef(cur, k, dirZ, rz);
                const int b2 = b1 >= 0 ? MapB::linkRef(rz, b1, dirX, nref) : -1;
                if (a2 < 0 || a2 != b2)
                {
                    failGX = gx; failGZ = gz; failK = k; failDir = dirX * 10 + dirZ; failWhy = a1 < 0 ? 11 : a2 < 0 ? 12 : b1 < 0 ? 13 : b2 < 0 ? 14 : 15;
                    failT = (float)tEnter;
                    return false;
                }
                if (!fltAll && (!flt.allowed(m.area(rx, a1)) || !flt.allowed(m.area(rz, b1))))
                {
                    failWhy = 5;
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
                failGX = gx; failGZ = gz; failK = k; failDir = -1; failWhy = 2;
                failT = (float)tEnter;
                return false;
            }
            k = nk;
            cur = nref;
            if (!fltAll && !flt.allowed(m.area(cur, k)))
            {
                failWhy = 5;
                failT = (float)tEnter;
                return false;
            }
            if (visited)
                visited->push_back({ gx, gz, k, (float)tEnter });
        }
        if (gx != gx1 || gz != gz1)
        {
            failGX = gx; failGZ = gz; failK = k; failWhy = 3;
            return false;
        }
        if (kEnd)
            *kEnd = k;
        if (!(k1 < 0 || k == k1))
        {
            failGX = gx; failGZ = gz; failK = k; failWhy = 4;
            return false;
        }
        return true;
    }

    // ---------------------------------------------------------------- the wander point
    // the owner's rule: from p in the direction (wx, wy) (world, unit) for dist yd, walk the grid under the filter until
    // blocked (a missing link, a corner the strict rule refuses, or a level the filter excludes), then stop 0.5 yd before
    // the block. The walk is the straight walk above, so every cell it passes is linked and allowed by the filter.
    // Returns false when p has no level; out gets the point, *cells the cells passed.
    bool wanderPoint(const V3& p, float wx, float wy, float dist, V3& out, int* cells = nullptr, bool* blocked = nullptr)
    {
        fltAll = flt.all();
        m.beginQuery();
        const Loc a = locate(p);
        if (!a.ok())
            return false;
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
        CellRef c = m.cell(v[i].GX, v[i].GZ);
        out = V3{ (float)((Z - GOFF) * CELL), (float)((X - GOFF) * CELL), m.height(v[i].GX, v[i].GZ, c, v[i].k) };
        if (cells)
            *cells = (int)(i + 1);
        if (blocked)
            *blocked = !full;
        if (!fltAll)
            for (size_t j = 0; j <= i; ++j)
            {
                CellRef cj = m.cell(v[j].GX, v[j].GZ);
                if (!flt.allowed(m.area(cj, v[j].k)))
                    ++wanderFilterViolations;
            }
        return true;
    }
    long wanderFilterViolations = 0;

    // ---------------------------------------------------------------- piece graph
    struct PNode
    {
        int64_t key;         // the node (a piece or a superpiece)
        float X, Z;          // entry point
        float g, f;
        int parent;
        float pa[2], pb[2];  // the portal crossed to come here (on the boundary, narrowed by half a cell)
        int dir;             // direction of that crossing
        int ca[2], cb[2];    // the cells of this piece at the portal's two ends
        bool closed;
        bool viaOff;         // entered by an off-mesh link from (oa) to (ob)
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

    static bool heapLess(const std::pair<float, int>& a, const std::pair<float, int>& b) { return a.first > b.first; }
    void heapPush(float f, int i)
    {
        heap.push_back({ f, i });
        std::push_heap(heap.begin(), heap.end(), heapLess);
    }
    int heapPop()
    {
        std::pop_heap(heap.begin(), heap.end(), heapLess);
        const int i = heap.back().second;
        heap.pop_back();
        return i;
    }

    int pieceSearch(const Loc& s, const Loc& e, bool& found)
    {
        pn.clear();
        heap.clear();
        pmap.reset((size_t)std::max(pieceLimit, limitNow) * 4);
        const CellRef cs = m.cell(s.GX, s.GZ), ce = m.cell(e.GX, e.GZ);
        const int64_t ekey = MapB::pieceKeyOf(ce, e.k);
        PNode n0{};
        n0.key = MapB::pieceKeyOf(cs, s.k);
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
        while (!heap.empty())
        {
            const int ci = heapPop();
            if (pn[ci].closed)
                continue;
            pn[ci].closed = true;
            st.pieceExpanded++;
            if (pn[ci].key == ekey)
            {
                found = true;
                return ci;
            }
            const PNode cur = pn[ci];
            m.nodeLinks(cur.key, [&](const NodeLink& l) {
                if (!fltAll && !flt.maskAny(m.pieceGroup(l.key)))
                    return;
                if (useAllowed && allowed.find(m.coarseOf(l.key)) < 0)
                    return;
                if (l.kind == 1 && !useOffMesh)
                    return;
                if (l.kind == 1)
                {
                    // an off-mesh link: to its start, across, entered at its end
                    const float ax = l.off->aGX + 0.5f, az = l.off->aGZ + 0.5f, bx = l.off->bGX + 0.5f, bz = l.off->bGZ + 0.5f;
                    const float g = cur.g + hypotf(ax - cur.X, az - cur.Z) + hypotf(bx - ax, bz - az);
                    int ni = pmap.find(l.key);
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
                const float g = cur.g + hypotf(px - cur.X, pz - cur.Z);
                const int64_t key = l.key;
                int ni = pmap.find(key);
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
                N.viaOff = false;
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
    bool useCoarse = true, useAllowed = false;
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
    int coarseLimit = 16384;
    bool useOffMesh = true;     // false: the off-mesh links (offmesh.txt, spawn exits) are not taken (the generator's report)
    float coarseWeight = 1.0f;  // round 3: heuristic weight of the coarse search
    bool coarseRing = true;     // round 3: the corridor holds the coarse path's neighbours too
    bool coarsePortals = true;  // round 3: coarse nodes entered on their crossing runs (else at their centres)
    int corridorLimit = 65536;

    // A* over the coarse nodes from the start's to the end's (positions: the start, the nodes' centres, the end);
    // fills allowed with the nodes of the path and their neighbours; false when the end's node is not reached
    bool coarseSearch(const Loc& s, const Loc& e, int64_t cs, int64_t ce)
    {
        co.clear();
        cheap.clear();
        cmapC.reset((size_t)coarseLimit * 4);
        co.push_back({ cs, s.X, s.Z, 0, -1, false });
        cmapC.put(cs, 0);
        auto push = [&](float f, int i) {
            cheap.push_back({ f, i });
            std::push_heap(cheap.begin(), cheap.end(), heapLess);
        };
        push(hypotf(e.X - s.X, e.Z - s.Z), 0);
        int goal = -1;
        while (!cheap.empty())
        {
            std::pop_heap(cheap.begin(), cheap.end(), heapLess);
            const int ci = cheap.back().second;
            cheap.pop_back();
            if (co[ci].closed)
                continue;
            co[ci].closed = true;
            st.coarseExpanded++;
            if (co[ci].key == ce)
            {
                goal = ci;
                break;
            }
            const CoNode cur = co[ci];
            m.coarseLinks(cur.key, [&](int64_t nk, const NodeLink& l) {
                const CoarseRec* r = m.coarseRec(nk);
                if (!r || (!fltAll && !flt.maskAny(r->group)))
                    return;
                float nx, nz;
                if (l.kind == 1 && !useOffMesh)
                    return;
                if (l.kind == 0 && coarsePortals)
                {
                    // entered on the crossing's run, at the point on the shortest way to the end (placement 2)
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
                int ni = cmapC.find(nk);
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
                    if ((int)co.size() >= coarseLimit)
                        return;
                    ni = (int)co.size();
                    co.push_back({ nk, nx, nz, g, ci, false });
                    cmapC.put(nk, ni);
                }
                push(g + coarseWeight * hypotf(e.X - nx, e.Z - nz), ni);
            });
        }
        if (goal < 0)
            return false;
        st.coarseFound = true;
        allowed.reset(4096);
        int na = 0;
        for (int i = goal; i >= 0; i = co[i].parent)
        {
            if (allowed.find(co[i].key) < 0)
                allowed.put(co[i].key, na++);
            if (coarseRing)
            m.coarseLinks(co[i].key, [&](int64_t nk, const NodeLink&) {
                if (allowed.find(nk) < 0 && na < 1500)
                    allowed.put(nk, na++);
            });
        }
        return true;
    }

    // the level of node key (a piece or a superpiece) in cell (gx, gz), or -1
    int levelOfPiece(int gx, int gz, int64_t key)
    {
        const CellRef c = m.cell(gx, gz);
        if (!c.be)
            return -1;
        for (int k = 0; k < c.n; ++k)
            if (MapB::pieceKeyOf(c, k) == key)
                return k;
        return -1;
    }

    // ---------------------------------------------------------------- cell A* (corridor-bounded or free)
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

    // a box the cell search stays in (a local repair), or none
    bool boxOn = false;
    int bx0 = 0, bz0 = 0, bx1 = 0, bz1 = 0;
    long localRepairs = 0, localRepairFails = 0;
    bool inCorridor(int GX, int GZ, int k)
    {
        if (boxOn && (GX < bx0 || GX > bx1 || GZ < bz0 || GZ > bz1))
            return false;
        if (corrKeys.empty())
            return true;
        const CellRef c = m.cell(GX, GZ);
        return std::binary_search(corrKeys.begin(), corrKeys.end(), MapB::pieceKeyOf(c, k));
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
            cn[ci].closed = true;
            st.cellExpanded++;
            const CNode cur = cn[ci];
            if (cur.GX == b.GX && cur.GZ == b.GZ && cur.k == b.k)
            {
                goal = ci;
                break;
            }
            int orth[4];
            for (int dir = 0; dir < 4; ++dir)
                orth[dir] = m.link(cur.GX, cur.GZ, cur.k, dir);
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
                }
                else
                {
                    static const int dxs[4] = { 2, 2, 0, 0 }, dzs[4] = { 1, 3, 1, 3 };
                    const int ddx = dxs[d8 - 4], ddz = dzs[d8 - 4];
                    if (orth[ddx] < 0 || orth[ddz] < 0)
                        continue;
                    const int a2 = m.link(cur.GX + dX(ddx), cur.GZ, orth[ddx], ddz);
                    const int b2 = m.link(cur.GX, cur.GZ + dZ(ddz), orth[ddz], ddx);
                    if (a2 < 0 || a2 != b2)
                        continue;
                    if (!flt.allowed(m.cellArea(cur.GX + dX(ddx), cur.GZ, orth[ddx])) ||
                        !flt.allowed(m.cellArea(cur.GX, cur.GZ + dZ(ddz), orth[ddz])))
                        continue;
                    nx = cur.GX + dX(ddx);
                    nz = cur.GZ + dZ(ddz);
                    nk = a2;
                    cost = 1.41421356f;
                }
                if (!flt.allowed(m.cellArea(nx, nz, nk)))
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
            int lk, rk;              // levels of the piece entered, at the two ends
            int lgx, lgz, rgx, rgz;  // its cells
            int slk, srk;            // levels of the piece left
            int slgx, slgz, srgx, srgz;
            int64_t q, sq;           // the nodes entered and left (levels found when the corner is used)
        };
        std::vector<Portal> P;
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
            p.lk = p.rk = p.slk = p.srk = -2;
            P.push_back(p);
        }
        Portal last;
        last.lx = last.rx = b.X;
        last.lz = last.rz = b.Z;
        last.lgx = last.rgx = last.slgx = last.srgx = b.GX;
        last.lgz = last.rgz = last.slgz = last.srgz = b.GZ;
        last.lk = last.rk = last.slk = last.srk = b.k;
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
        corners.push_back(b);
        for (const Loc& c : corners)
            if (c.k < 0 || (c.dGX != 0 && c.dk < 0))
                return false;
        return true;
    }

    // ---------------------------------------------------------------- points
    void addPoints(const std::vector<Step>& cells, const Loc& a, const Loc& b, bool first)
    {
        const float segLen = hypotf(b.X - a.X, b.Z - a.Z) * (float)CELL;
        const int n = std::max(1, (int)ceil(segLen / pointStep));
        size_t si = 0;
        for (int i = first ? 0 : 1; i <= n; ++i)
        {
            const float f = (float)i / n;
            while (si + 1 < cells.size() && cells[si + 1].t <= f)
                ++si;
            const Step& s = cells[si];
            const float X = a.X + (b.X - a.X) * f, Z = a.Z + (b.Z - a.Z) * f;
            const float h = m.height(s.GX, s.GZ, s.k);
            points.push_back({ (float)((Z - GOFF) * CELL), (float)((X - GOFF) * CELL), h });
        }
    }

    // round 3: the points of a funnel segment without the walk. A funnel segment lies inside the corridor's pieces
    // (convex, fully linked, entered through portals narrowed by half a cell), so the walk can only confirm it; each
    // point takes the level of the corridor piece that holds its cell. False when a point's cell holds no corridor
    // level (a point on a cell edge next to another piece): the caller walks that segment.
    bool fastEmit = false;
    bool boxFilter = false;   // a restricted filter searches cells in a box (round 3's fallback candidate)
    float boxMargin = 16.0f;  // yd round the start and the end
    int boxCells = 40000;
    long fastFallbacks = 0;
    bool addPointsFast(const Loc& a, const Loc& b, bool first)
    {
        const float segLen = hypotf(b.X - a.X, b.Z - a.Z) * (float)CELL;
        const int n = std::max(1, (int)ceil(segLen / pointStep));
        const size_t p0 = points.size();
        for (int i = first ? 0 : 1; i <= n; ++i)
        {
            const float f = (float)i / n;
            const float X = a.X + (b.X - a.X) * f, Z = a.Z + (b.Z - a.Z) * f;
            int gx = (int)floorf(X), gz = (int)floorf(Z), k = -1;
            if (i == 0)
            {
                gx = a.GX; gz = a.GZ; k = a.k;
            }
            else if (i == n)
            {
                gx = b.GX; gz = b.GZ; k = b.k;
            }
            else
            {
                const CellRef c = m.cell(gx, gz);
                for (int j = 0; j < c.n && k < 0; ++j)
                    if (std::binary_search(corrKeys.begin(), corrKeys.end(), MapB::pieceKeyOf(c, j)))
                        k = j;
            }
            if (k < 0)
            {
                points.resize(p0);
                ++fastFallbacks;
                return false;
            }
            points.push_back({ (float)((Z - GOFF) * CELL), (float)((X - GOFF) * CELL), m.height(gx, gz, k) });
        }
        return true;
    }

    bool emitCorners(const std::vector<Loc>& corners)
    {
        std::vector<Step> cells;
        for (size_t i = 1; i < corners.size(); ++i)
        {
            cells.clear();
            const Loc from = corners[i - 1].depart();
            if (fastEmit && !corners[i].jump && addPointsFast(from, corners[i], i == 1))
                continue;
            if (corners[i].jump)
            {
                // an off-mesh link: its two ends, no walk
                if (i == 1)
                    points.push_back({ (float)((from.Z - GOFF) * CELL), (float)((from.X - GOFF) * CELL), m.height(from.GX, from.GZ, from.k) });
                points.push_back({ (float)((corners[i].Z - GOFF) * CELL), (float)((corners[i].X - GOFF) * CELL),
                                   m.height(corners[i].GX, corners[i].GZ, corners[i].k) });
                continue;
            }
            if (!walk(from, corners[i].X, corners[i].Z, corners[i].GX, corners[i].GZ, corners[i].k, &cells))
            {
                // only a restricted filter can stop a funnel segment (a piece holding excluded levels): repair the
                // segment alone with a cell search in a box around it (8 yd margin), pulled straight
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
        const int M = (int)(16.0 / CELL);
        boxOn = true;
        bx0 = std::min(a.GX, b.GX) - M;
        bx1 = std::max(a.GX, b.GX) + M;
        bz0 = std::min(a.GZ, b.GZ) - M;
        bz1 = std::max(a.GZ, b.GZ) + M;
        std::vector<int64_t> savedCorr;
        savedCorr.swap(corrKeys);
        std::vector<Step> cells;
        const int lim = cellLimit;
        cellLimit = 20000;
        const bool reached = cellSearch(a, b, cells);
        cellLimit = lim;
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
        for (size_t i = 1; i < cs.size(); ++i)
        {
            w.clear();
            if (!walk(cs[i - 1], cs[i].X, cs[i].Z, cs[i].GX, cs[i].GZ, cs[i].k, &w))
                return false;
            addPoints(w, cs[i - 1], cs[i], first && i == 1);
        }
        return true;
    }

    bool find(const V3& from, const V3& to)
    {
        st = SearchStats();
        limitNow = pieceLimit;
        fltAll = flt.all();
        points.clear();
        kind = PK_NOPATH;
        length = 0;
        m.beginQuery();
        double t0 = nowNs();
        Loc s = locate(from);
        Loc e = locate(to);
        double t1 = nowNs();
        tLocate += t1 - t0;
        if (!s.ok() || !e.ok())
            return false;
        kind = PK_NORMAL;
        const CellRef csr = m.cell(s.GX, s.GZ);
        // with a filter that excludes steep levels, the components without them
        // (the box search works on pieces that mix steep and other levels, so it has only the first components)
        const bool noSteep = (flt.exclude & NAV_STEEP_SLOPES) != 0 && !boxFilter;
        const uint32_t cs = noSteep ? m.comp2(csr, s.k) : m.comp(csr, s.k);
        const CellRef cer = m.cell(e.GX, e.GZ);
        // (without the off-mesh links the components, which count them, say nothing: the search's limits decide)
        if (useOffMesh && !MapB::reaches(csr, cs, noSteep ? m.comp2(cer, e.k) : m.comp(cer, e.k), noSteep))
        {
            st.unreachable = true;
            kind = PK_INCOMPLETE;
            const Loc e2 = locate(to, 10.0f, cs);
            if (e2.ok())
                e = e2;
            else
                limitNow = unreachableLimit;
        }
        std::vector<Step> cells;
        t0 = nowNs();
        if (walk(s, e.X, e.Z, e.GX, e.GZ, e.k, &cells))
        {
            st.straight = true;
            addPoints(cells, s, e, true);
            finish();
            tStraight += nowNs() - t0;
            return true;
        }
        tStraight += nowNs() - t0;
        std::vector<Loc> corners;
        if (boxFilter && !fltAll)
        {
            // round 3, the fallback candidate: a restricted filter's path is a cell A* in a fixed box round the start
            // and the end (boxMargin yd), bounded by boxCells cells, pulled straight
            const int M = (int)(boxMargin / CELL);
            boxOn = true;
            bx0 = std::min(s.GX, e.GX) - M;
            bx1 = std::max(s.GX, e.GX) + M;
            bz0 = std::min(s.GZ, e.GZ) - M;
            bz1 = std::max(s.GZ, e.GZ) + M;
            corrKeys.clear();
            const int lim = cellLimit;
            cellLimit = boxCells;
            t0 = nowNs();
            const bool reached = cellSearch(s, e, cells);
            cellLimit = lim;
            boxOn = false;
            if (!reached)
                kind = PK_INCOMPLETE;
            pull(s, cells, e, reached, corners);
            emitCorners(corners);
            tPiece += nowNs() - t0;
            finish();
            return true;
        }
        if (mode == 1)
        {
            corrKeys.clear();
            const bool reached = cellSearch(s, e, cells);
            if (!reached)
                kind = PK_INCOMPLETE;
            pull(s, cells, e, reached, corners);
            emitCorners(corners);
            finish();
            return true;
        }
        bool found;
        t0 = nowNs();
        int last;
        {
            const CellRef cs0 = m.cell(s.GX, s.GZ), ce0 = m.cell(e.GX, e.GZ);
            const int64_t ks = m.coarseOf(MapB::pieceKeyOf(cs0, s.k)), ke = m.coarseOf(MapB::pieceKeyOf(ce0, e.k));
            useAllowed = useCoarse && ks != ke && !st.unreachable && coarseSearch(s, e, ks, ke);
            // inside the coarse corridor the search is bounded by the corridor's pieces, not by pieceLimit
            const int l0 = limitNow;
            if (useAllowed)
                limitNow = corridorLimit;
            last = pieceSearch(s, e, found);
            limitNow = l0;
            if (useAllowed && !found)
            {
                // the corridor of the coarse level did not hold the way (a filter, or a coarse node joined only
                // through another cluster): the whole search
                st.coarseFallback = true;
                useAllowed = false;
                st.pieceLimit = false;
                last = pieceSearch(s, e, found);
            }
            useAllowed = false;
        }
        if (!found && st.pieceLimit && !st.unreachable && retryLimit > 0 && !st.coarseFound)
        {
            // the end is in the start's component, so a path exists: search again, greedier and further (the bound
            // of this second search is retryLimit nodes)
            const float w0 = hWeight;
            const int l0 = limitNow;
            hWeight = retryWeight;
            limitNow = retryLimit;
            st.retried = true;
            last = pieceSearch(s, e, found);
            hWeight = w0;
            limitNow = l0;
        }
        tPiece += nowNs() - t0;
        std::vector<int> path;
        for (int i = last; i >= 0; i = pn[i].parent)
            path.push_back(i);
        std::reverse(path.begin(), path.end());
        st.corridor = (int)path.size();
        Loc goal = e;
        if (!found)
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
        t0 = nowNs();
        bool fok = true;
        {
            corners.clear();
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
                    a.X = a.GX + 0.5f; a.Z = a.GZ + 0.5f;
                    fok = funnel(segStart, a, seg, part);
                    corners.insert(corners.end(), corners.empty() ? part.begin() : part.begin() + 1, part.end());
                    Loc b;
                    b.GX = N.ob[0]; b.GZ = N.ob[1]; b.k = N.ob[2];
                    b.X = b.GX + 0.5f; b.Z = b.GZ + 0.5f;
                    b.jump = true;
                    corners.push_back(b);
                    b.jump = false;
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
        t1 = nowNs();
        tFunnel += t1 - t0;
        if (fok)
        {
            st.corners = (int)corners.size();
            lastCorners = corners;
            if (fastEmit)
            {
                corrKeys.clear();
                for (int i : path)
                    corrKeys.push_back(pn[i].key);
                std::sort(corrKeys.begin(), corrKeys.end());
            }
            const bool eok = emitCorners(corners);
            tEmit += nowNs() - t1;
            if (eok)
            {
                finish();
                return true;
            }
        }
        // by construction not reached: count it, then the cell A* in the corridor
        ++constructionErrors;
        st.repairs++;
        points.clear();
        corrKeys.clear();
        for (int i : path)
            corrKeys.push_back(pn[i].key);
        std::sort(corrKeys.begin(), corrKeys.end());
        const bool reached = cellSearch(s, goal, cells);
        if (!reached)
            kind = PK_INCOMPLETE;
        pull(s, cells, goal, reached, corners);
        emitCorners(corners);
        finish();
        return true;
    }

    void finish()
    {
        length = 0;
        for (size_t i = 1; i < points.size(); ++i)
        {
            const V3 &a = points[i - 1], &b = points[i];
            length += sqrtf((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        }
    }
};
}
