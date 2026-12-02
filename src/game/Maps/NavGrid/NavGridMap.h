// The navigation grid at run time: a map's tile files (read or memory-mapped), the cell accessor with the decode cache,
// the pieces, their links and the coarse level.
#pragma once
#include "NavGridData.h"
#include "NavGridFormat.h"
#include <algorithm>
#include <deque>
#include <fcntl.h>
#include <memory>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace NavGrid
{
static const int GOFF = 64000;

inline int dX(int d) { static const int o[4] = { -1, 0, 1, 0 }; return o[d]; }
inline int dZ(int d) { static const int o[4] = { 0, 1, 0, -1 }; return o[d]; }

struct TileB
{
    TileHeader h;
    const BlockEntry* e = nullptr;
    const uint8_t* blob = nullptr;
    const PieceRec* pieces = nullptr;
    const uint32_t* adjStart = nullptr;
    const AdjPacked* adj = nullptr;
    const uint8_t* lists = nullptr;
    const uint32_t* comps = nullptr;
    const OffRec* offm = nullptr;
    const CoarseRec* coarse = nullptr;
    const uint32_t* cadjStart = nullptr;
    const CoarseLink* cadj = nullptr;
    const uint32_t* comps2 = nullptr;
    const uint16_t* pieceComp2 = nullptr;
    const uint32_t* exits2 = nullptr;
    const uint16_t* pieceCoarse = nullptr;
    int tx = 0, tz = 0;
    std::vector<uint8_t> own;
    void* map = nullptr;
    size_t mapLen = 0;
    size_t bytes() const { return sizeof(TileHeader) + NBLOCKS * sizeof(BlockEntry) + h.blobSize; }
    ~TileB()
    {
        if (map)
            munmap(map, mapLen);
    }
    bool load(const std::string& path, bool useMmap)
    {
        const uint8_t* p = nullptr;
        if (useMmap)
        {
            const int fd = open(path.c_str(), O_RDONLY);
            if (fd < 0)
                return false;
            struct stat st;
            fstat(fd, &st);
            mapLen = st.st_size;
            map = mmap(nullptr, mapLen, PROT_READ, MAP_PRIVATE, fd, 0);
            close(fd);
            if (map == MAP_FAILED)
            {
                map = nullptr;
                return false;
            }
            p = (const uint8_t*)map;
        }
        else
        {
            FILE* f = fopen(path.c_str(), "rb");
            if (!f)
                return false;
            fseek(f, 0, SEEK_END);
            const long n = ftell(f);
            fseek(f, 0, SEEK_SET);
            own.resize(n);
            if (fread(own.data(), 1, n, f) != (size_t)n)
            {
                fclose(f);
                return false;
            }
            fclose(f);
            p = own.data();
        }
        memcpy(&h, p, sizeof(h));
        e = (const BlockEntry*)(p + sizeof(h));
        blob = p + sizeof(h) + NBLOCKS * sizeof(BlockEntry);
        pieces = (const PieceRec*)(blob + h.piecesOff);
        adjStart = (const uint32_t*)(blob + h.piecesOff + h.nPieces * sizeof(PieceRec));
        adj = (const AdjPacked*)(blob + h.adjOff);
        lists = blob + h.listsOff;
        comps = (const uint32_t*)(blob + h.compsOff);
        offm = (const OffRec*)(blob + h.offOff);
        coarse = (const CoarseRec*)(blob + h.coarseOff);
        cadjStart = (const uint32_t*)(blob + h.coarseOff + h.nCoarse * sizeof(CoarseRec));
        cadj = (const CoarseLink*)(blob + h.cadjOff);
        comps2 = (const uint32_t*)(blob + h.comps2Off);
        pieceComp2 = (const uint16_t*)(blob + h.pieceComp2Off);
        exits2 = (const uint32_t*)(blob + h.exits2Off);
        pieceCoarse = (const uint16_t*)(blob + h.pieceCoarseOff);
        tx = h.tix + 32;
        tz = h.tiz + 32;
        return !memcmp(h.magic, "NGT1", 4) && h.version == VERSION;
    }
};

// What the search needs of one cell. Uniform blocks and single-area sheet blocks are answered without a decode.
struct CellRef
{
    const TileB* t = nullptr;
    const BlockEntry* be = nullptr;  // null: no tile or empty block
    DecBlock* db = nullptr;           // decoded (general always; sheet when it has more than one area or for heights)
    const uint8_t* pay = nullptr;
    int c = 0;                        // cell index in the block
    int n = 0, k0 = 0;                // levels and the first level's index in db
    uint8_t uarea = 0;                // the area of a uniform or single-area sheet block
    bool multiArea = false;           // a sheet block of several areas: area() decodes it
    int64_t key = -1;                 // the block's key, for a later decode
    int GX = 0, GZ = 0;
};

// a link of a piece, seen from it: the neighbour piece and the boundary segment (global cell coordinates), or an
// off-mesh link (kind 1: from the cell aGX, aGZ level ak in this piece to bGX, bGZ level bk in the neighbour)
struct NodeLink
{
    int64_t key;
    int orient;      // 0: boundary x = line, run along z; 1: z = line, run along x
    int line;
    int lo, hi;
    int dir;         // direction of the crossing: 0 -x, 1 +z, 2 +x, 3 -z
    uint8_t group;   // the neighbour's filter groups
    int kind;        // 0 portal, 1 off-mesh
    const OffRec* off;
};

// piece keys: tile x << 40 | tile z << 32 | piece number
inline int64_t pieceKey(int tx, int tz, uint32_t id) { return ((int64_t)tx << 40) | ((int64_t)tz << 32) | id; }

struct MapB
{
    int map = 0;
    std::unique_ptr<TileB> tiles[64][64];
    MapTerrain terr;
    std::deque<DecBlock> pool;
    std::vector<int64_t> keys;
    std::vector<DecBlock*> vals;
    size_t used = 0, poolMax = 4096;
    long decodes = 0, heightDecodes = 0, heightLookups = 0;

    MapB() : keys(16384, -1), vals(16384, nullptr) {}

    // the tiles the map index DIR/NAME.ngm lists (NAME_AA_BB.ngt); the number loaded, or -1 without a valid index
    int loadIndex(const std::string& dir, const std::string& name, bool useMmap)
    {
        FILE* f = fopen((dir + "/" + name + ".ngm").c_str(), "rb");
        if (!f)
            return -1;
        MapIndexHeader ih;
        if (fread(&ih, sizeof(ih), 1, f) != 1 || memcmp(ih.magic, "NGM1", 4) || ih.version != VERSION)
        {
            fclose(f);
            return -1;
        }
        std::vector<MapIndexTile> list(ih.nTiles);
        const bool ok = fread(list.data(), sizeof(MapIndexTile), list.size(), f) == list.size();
        fclose(f);
        if (!ok)
            return -1;
        int n = 0;
        for (const MapIndexTile& it : list)
        {
            if (it.tix < -32 || it.tix > 31 || it.tiz < -32 || it.tiz > 31)
                continue;
            char fn[256];
            snprintf(fn, sizeof(fn), "/%s_%02d_%02d.ngt", name.c_str(), it.tix + 32, it.tiz + 32);
            auto t = std::make_unique<TileB>();
            if (!t->load(dir + fn, useMmap))
                continue;
            tiles[it.tix + 32][it.tiz + 32] = std::move(t);
            ++n;
        }
        return n;
    }

    void beginQuery()
    {
        if (used > poolMax)
            clearDecoded();
        if (lused > linkMax)
            clearLinks();
    }
    void setLinkMax(size_t n)
    {
        linkMax = n;
        size_t t = 1;
        while (t < n * 4)
            t <<= 1;
        lkeys.assign(t, -1);
        loff.assign(t, 0);
        lcnt.assign(t, 0);
        lused = 0;
        larena.clear();
    }
    void clearLinks()
    {
        std::fill(lkeys.begin(), lkeys.end(), -1);
        lused = 0;
        larena.clear();
    }
    struct BlockSlot
    {
        int64_t key = -1;
        const TileB* t = nullptr;
        const BlockEntry* be = nullptr;
        DecBlock* db = nullptr;
        const uint8_t* pay = nullptr;
        uint8_t uarea = 0;
        bool multiArea = false;
    };
    BlockSlot bslot[64];
    // the links of the nodes a search expanded, with the neighbours' groups: kept until clearCache
    std::vector<int64_t> lkeys = std::vector<int64_t>(1 << 20, -1);
    std::vector<uint32_t> loff = std::vector<uint32_t>(1 << 20), lcnt = std::vector<uint32_t>(1 << 20);
    size_t linkMax = 1 << 18;  // nodes whose links stay cached
    std::vector<NodeLink> larena;
    size_t lused = 0;
    long linkBuilds = 0;
    uint32_t maxLinks = 0;  // the most links of one node seen
    void clearCache()
    {
        clearLinks();
        clearDecoded();
    }
    void clearDecoded()
    {
        std::fill(keys.begin(), keys.end(), -1);
        used = 0;
        for (BlockSlot& b : bslot)
            b.key = -1;
    }

    size_t bytes() const
    {
        size_t s = 0;
        for (int x = 0; x < 64; ++x)
            for (int z = 0; z < 64; ++z)
                if (tiles[x][z])
                    s += tiles[x][z]->bytes();
        return s;
    }

    const TileB* tile(int GX, int GZ) const
    {
        if (GX < 0 || GZ < 0)
            return nullptr;
        const int tx = GX / TILE_CELLS, tz = GZ / TILE_CELLS;
        if (tx > 63 || tz > 63)
            return nullptr;
        return tiles[tx][tz].get();
    }

    DecBlock* decoded(const TileB* t, const BlockEntry* be, const uint8_t* pay, int64_t key)
    {
        size_t m = keys.size() - 1, h = (size_t)(key * 0x9E3779B97F4A7C15ull) >> 40 & m;
        while (keys[h] != -1)
        {
            if (keys[h] == key)
                return vals[h];
            h = (h + 1) & m;
        }
        if (used >= keys.size() / 2)
        {
            std::vector<int64_t> ok = keys;
            std::vector<DecBlock*> ov = vals;
            keys.assign(ok.size() * 2, -1);
            vals.assign(ok.size() * 2, nullptr);
            m = keys.size() - 1;
            for (size_t i = 0; i < ok.size(); ++i)
                if (ok[i] != -1)
                {
                    size_t g = (size_t)(ok[i] * 0x9E3779B97F4A7C15ull) >> 40 & m;
                    while (keys[g] != -1)
                        g = (g + 1) & m;
                    keys[g] = ok[i];
                    vals[g] = ov[i];
                }
            h = (size_t)(key * 0x9E3779B97F4A7C15ull) >> 40 & m;
            while (keys[h] != -1)
                h = (h + 1) & m;
        }
        if (used >= pool.size())
            pool.emplace_back();
        DecBlock* d = &pool[used++];
        if (be->type() == BT_GENERAL)
            decodeGeneral(pay, t->h.hbase, *d);
        else
            decodeSheet(pay, t->h.hbase, *d);
        ++decodes;
        keys[h] = key;
        vals[h] = d;
        return d;
    }

    CellRef cell(int GX, int GZ)
    {
        CellRef r;
        if (GX < 0 || GZ < 0)
            return r;
        const int GBX = GX >> 4, GBZ = GZ >> 4;
        const int64_t key = ((int64_t)GBX << 20) | GBZ;
        BlockSlot& bs = bslot[(GBX * 7 + GBZ) & 63];
        r.c = (GX & 15) + ((GZ & 15) << 4);
        if (bs.key != key)
        {
            bs.key = key;
            bs.be = nullptr;
            bs.db = nullptr;
            bs.pay = nullptr;
            bs.multiArea = false;
            bs.t = tile(GX, GZ);
            if (bs.t)
            {
                const BlockEntry* be = &bs.t->e[(GBX % BLOCKS) + (GBZ % BLOCKS) * BLOCKS];
                switch (be->type())
                {
                case BT_UNIFORM:
                    bs.be = be;
                    bs.pay = bs.t->blob + be->uniformOffset();
                    bs.uarea = (uint8_t)be->area();
                    bs.multiArea = false;
                    break;
                case BT_SHEET:
                {
                    bs.be = be;
                    bs.pay = bs.t->blob + be->uniformOffset();
                    const SheetBody b = parseSheet(bs.pay);
                    bs.uarea = b.pal[0];
                    bs.multiArea = b.P > 1;
                    break;
                }
                case BT_GENERAL:
                    bs.be = be;
                    bs.pay = bs.t->blob + be->generalOffset();
                    bs.db = decoded(bs.t, be, bs.pay, key);
                    break;
                default:
                    break;
                }
            }
        }
        r.t = bs.t;
        r.be = bs.be;
        r.pay = bs.pay;
        r.db = bs.db;
        r.uarea = bs.uarea;
        r.multiArea = bs.multiArea;
        r.key = key;
        r.GX = GX;
        r.GZ = GZ;
        if (!r.be)
            return r;
        if (r.be->type() != BT_GENERAL)
        {
            r.n = 1;
            r.k0 = r.c;
            return r;
        }
        r.k0 = r.db->cellStart[r.c];
        r.n = r.db->cellStart[r.c + 1] - r.k0;
        return r;
    }

    static bool general(const CellRef& r) { return r.be->type() == BT_GENERAL; }
    uint8_t area(CellRef& r, int k)
    {
        if (r.db)
            return r.db->area[r.k0 + k];
        if (!r.multiArea)
            return r.uarea;
        r.db = decoded(r.t, r.be, r.pay, r.key);
        return r.db->area[r.k0 + k];
    }
    // the tile's piece number of level k of the cell
    static uint32_t pieceId(const CellRef& r, int k)
    {
        if (r.be->single())
            return r.be->ref;
        const uint8_t* L = r.t->lists + (r.be->ref & 0x7fffffff);
        uint16_t cnt;
        memcpy(&cnt, L, 2);
        const bool u16 = r.t->h.flags & 1;
        auto at = [&](int i) -> uint32_t {
            if (u16)
            {
                uint16_t v;
                memcpy(&v, L + 2 + 2 * i, 2);
                return v;
            }
            uint32_t v;
            memcpy(&v, L + 2 + 4 * i, 4);
            return v;
        };
        if (r.n > 1)
            return at(r.db->pidx[r.k0 + k]);
        const int li = r.GX % TILE_CELLS, lj = r.GZ % TILE_CELLS;
        for (int i = 0; i < cnt; ++i)
        {
            const uint32_t id = at(i);
            if (r.t->pieces[id].contains(li, lj))
                return id;
        }
        return 0x3fffff;
    }
    static int64_t pieceKeyOf(const CellRef& r, int k) { return pieceKey(r.t->tx, r.t->tz, pieceId(r, k)); }
    uint32_t comp(const CellRef& r, int k) const { return r.t->comps[r.t->pieces[pieceId(r, k)].compIdx()]; }
    // the component without steep levels (a filter that excludes them)
    uint32_t comp2(const CellRef& r, int k) const
    {
        const uint16_t i = r.t->pieceComp2[pieceId(r, k)];
        return i == 0xffff ? 0xffffffffu : r.t->comps2[i];
    }
    // a path from component a to component b exists: the same, or a one-way link from a to b (second: in the
    // components without steep levels)
    static bool reaches(const CellRef& r, uint32_t a, uint32_t b, bool second = false)
    {
        if (a == b)
            return true;
        const uint32_t* x = second ? r.t->exits2 : (const uint32_t*)(r.t->blob + r.t->h.exitsOff);
        for (uint32_t i = 0; i < r.t->h.nExits; ++i)
            if (x[2 * i] == a && x[2 * i + 1] == b)
                return true;
        return false;
    }

    // side links of a uniform or sheet block: "[west16, nW, conns][south16, nS, conns]" for the sides that are not
    // simple (a sheet's start after its u16 body offset and u16 pad)
    static const uint8_t* sideBase(const BlockEntry* be, const uint8_t* pay) { return be->type() == BT_SHEET ? pay + 4 : pay; }
    static uint8_t uniformSide(const CellRef& r, int side)
    {
        const int ci = r.c & (BLOCK - 1), cj = r.c >> 4;
        if (side == 0)
        {
            if (ci > 0 || r.be->westSimple())
                return 0;
            return sideBase(r.be, r.pay)[cj];
        }
        if (cj > 0 || r.be->southSimple())
            return 0;
        const uint8_t* p = sideBase(r.be, r.pay);
        if (!r.be->westSimple())
            p += 16;
        return p[ci];
    }
    static uint8_t westOf(const CellRef& r, int k) { return general(r) ? r.db->west[r.k0 + k] : uniformSide(r, 0); }
    static uint8_t southOf(const CellRef& r, int k) { return general(r) ? r.db->south[r.k0 + k] : uniformSide(r, 1); }

    // the partner of level k of cell ref a in direction dir, given the neighbour's ref b; -1 when none
    static int linkRef(const CellRef& a, int k, int dir, const CellRef& b)
    {
        if (!a.be || !b.be)
            return -1;
        if (dir == 0)
        {
            const uint8_t v = westOf(a, k);
            return v == 0xff || v >= b.n ? -1 : v;
        }
        if (dir == 3)
        {
            const uint8_t v = southOf(a, k);
            return v == 0xff || v >= b.n ? -1 : v;
        }
        for (int m = 0; m < b.n; ++m)
            if ((dir == 2 ? westOf(b, m) : southOf(b, m)) == k)
                return m;
        return -1;
    }
    int link(int GX, int GZ, const CellRef& r, int k, int dir)
    {
        const CellRef q = cell(GX + dX(dir), GZ + dZ(dir));
        return linkRef(r, k, dir, q);
    }
    int link(int GX, int GZ, int k, int dir)
    {
        const CellRef r = cell(GX, GZ);
        return k < r.n ? link(GX, GZ, r, k, dir) : -1;
    }
    uint8_t cellArea(int GX, int GZ, int k)
    {
        CellRef r = cell(GX, GZ);
        return k < r.n ? area(r, k) : 0;
    }

    // the level's feet height
    float height(int GX, int GZ, const CellRef& r, int k)
    {
        float t = NAN;
        if (r.be && r.be->type() != BT_UNIFORM)
        {
            DecBlock* d = r.db ? r.db : decoded(r.t, r.be, r.pay, r.key);
            if (!d->heightsDone)
            {
                decodeHeights(*d);
                ++heightDecodes;
            }
            t = d->t[(r.db ? r.k0 : r.c) + k];
        }
        if (std::isnan(t))
        {
            ++heightLookups;
            const float wy = (float)((GX - GOFF + 0.5) * CELL), wx = (float)((GZ - GOFF + 0.5) * CELL);
            float h = 0;
            terr.height(wx, wy, h);
            t = h;
        }
        return t;
    }
    float height(int GX, int GZ, int k)
    {
        const CellRef r = cell(GX, GZ);
        return height(GX, GZ, r, k);
    }

    // ------------------------------------------------------------ the piece graph
    const TileB* tileAt(int tx, int tz) const { return tx >= 0 && tz >= 0 && tx < 64 && tz < 64 ? tiles[tx][tz].get() : nullptr; }
    const PieceRec* pieceRec(int64_t key) const
    {
        const TileB* t = tileAt((int)(key >> 40) & 63, (int)(key >> 32) & 255);
        return t ? &t->pieces[key & 0xffffffff] : nullptr;
    }
    uint8_t pieceGroup(int64_t key) const
    {
        const PieceRec* p = pieceRec(key);
        return p ? p->group() : 0;
    }

    // the coarse node of a piece; coarse keys as piece keys (tile x << 40 | tile z << 32 | number)
    int64_t coarseOf(int64_t pkey) const
    {
        const int tx = (int)(pkey >> 40) & 63, tz = (int)(pkey >> 32) & 255;
        const TileB* t = tileAt(tx, tz);
        return t ? pieceKey(tx, tz, t->pieceCoarse[pkey & 0xffffffff]) : -1;
    }
    const CoarseRec* coarseRec(int64_t ckey) const
    {
        const TileB* t = tileAt((int)(ckey >> 40) & 63, (int)(ckey >> 32) & 255);
        return t ? &t->coarse[ckey & 0xffffffff] : nullptr;
    }
    // the coarse links of a node: f(neighbour key, link) with the longest portal run as a NodeLink (kind 1: an
    // off-mesh link, no run)
    template <class F>
    void coarseLinks(int64_t ckey, F&& f) const
    {
        const int tx = (int)(ckey >> 40) & 63, tz = (int)(ckey >> 32) & 255;
        const TileB* t = tileAt(tx, tz);
        if (!t)
            return;
        static const int dtx[5] = { 0, -1, 1, 0, 0 }, dtz[5] = { 0, 0, 0, -1, 1 };
        const uint32_t id = (uint32_t)(ckey & 0xffffffff);
        const int X0 = tx * TILE_CELLS, Z0 = tz * TILE_CELLS;
        for (uint32_t i = t->cadjStart[id]; i < t->cadjStart[id + 1]; ++i)
        {
            const CoarseLink c = t->cadj[i];
            const int code = (int)(c.w0 >> 24) & 7;
            NodeLink l;
            l.key = pieceKey(tx + dtx[code], tz + dtz[code], c.w0 & 0xffffff);
            l.dir = (int)(c.w0 >> 27) & 3;
            l.kind = (int)(c.w0 >> 29) & 1;
            l.group = 0x7f;
            l.off = nullptr;
            l.orient = (l.dir == 0 || l.dir == 2) ? 0 : 1;
            const int line = (int)(c.w1 & 2047), lo = (int)((c.w1 >> 11) & 2047), len = (int)((c.w1 >> 22) & 511);
            l.line = (l.orient == 0 ? X0 : Z0) + line;
            l.lo = (l.orient == 0 ? Z0 : X0) + lo;
            l.hi = l.lo + len;
            f(l.key, l);
        }
    }

    template <class F>
    void nodeLinks(int64_t key, F&& f) const
    {
        const int tx = (int)(key >> 40) & 63, tz = (int)(key >> 32) & 255;
        const TileB* t = tileAt(tx, tz);
        if (!t)
            return;
        const uint32_t id = (uint32_t)(key & 0xffffffff);
        const PieceRec& p = t->pieces[id];
        const int X0 = tx * TILE_CELLS, Z0 = tz * TILE_CELLS;
        static const int dtx[5] = { 0, -1, 1, 0, 0 }, dtz[5] = { 0, 0, 0, -1, 1 };
        for (uint32_t i = t->adjStart[id]; i < t->adjStart[id + 1]; ++i)
        {
            const AdjPacked a = t->adj[i];
            NodeLink l;
            l.key = pieceKey(tx + dtx[a.tileCode()], tz + dtz[a.tileCode()], a.nb());
            l.dir = a.dir();
            l.group = 0x7f;  // looked up by the search when its filter needs it
            l.kind = a.kind();
            l.off = nullptr;
            if (l.kind != 0)
            {
                l.kind = 1;
                l.off = &t->offm[a.off()];
                l.orient = 0;
                l.line = l.lo = l.hi = 0;
                f(l);
                continue;
            }
            l.orient = (l.dir == 0 || l.dir == 2) ? 0 : 1;
            switch (l.dir)
            {
            case 0: l.line = X0 + p.x0(); break;
            case 2: l.line = X0 + p.x1() + 1; break;
            case 3: l.line = Z0 + p.z0(); break;
            default: l.line = Z0 + p.z1() + 1; break;
            }
            const int along0 = l.orient == 0 ? Z0 + p.z0() : X0 + p.x0();
            l.lo = along0 + a.off();
            l.hi = l.lo + a.len();
            f(l);
        }
    }
};

inline int toG(double world) { return (int)floor(world / CELL) + GOFF; }
inline double fromG(double g) { return (g - GOFF) * CELL; }
}
