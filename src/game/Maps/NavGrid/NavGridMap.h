// The navigation grid at run time: a map's tile files (memory-mapped or read), the read-only map data that every
// thread shares, the decode caches (one per thread, or one shared by all threads) and the view a search reads cells
// through. Heights a tile derives from the terrain come from a TerrainSource: the server's GridMap in the server, the
// generator's own .map reader in MoveMapGen.
#pragma once
#include "NavGridData.h"
#include "NavGridFormat.h"
#include <algorithm>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <zlib.h>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace NavGrid
{
static const int GOFF = 64000;
static const uint32_t NO_COMP = 0xffffffffu;

inline int dX(int d) { static const int o[4] = { -1, 0, 1, 0 }; return o[d]; }
inline int dZ(int d) { static const int o[4] = { 0, 1, 0, -1 }; return o[d]; }

inline int popcount64(uint64_t v)
{
#ifdef _MSC_VER
    return (int)__popcnt64(v);
#else
    return __builtin_popcountll(v);
#endif
}

// The crc32 of a whole file (zlib's), as the generator stores it; false when the file cannot be read.
inline bool fileCrc32(const std::string& path, uint32_t& crc)
{
    FILE* f = fopen(path.c_str(), "rb");
    if (!f)
        return false;
    std::vector<uint8_t> buf(1 << 20);
    uLong c = crc32(0L, Z_NULL, 0);
    size_t n;
    while ((n = fread(buf.data(), 1, buf.size(), f)) > 0)
        c = crc32(c, buf.data(), (uInt)n);
    const bool ok = !ferror(f);
    fclose(f);
    crc = (uint32_t)c;
    return ok;
}

// A file's bytes, memory-mapped read-only or read into memory.
class FileBytes
{
public:
    FileBytes() = default;
    FileBytes(const FileBytes&) = delete;
    FileBytes& operator=(const FileBytes&) = delete;
    ~FileBytes() { release(); }

    bool open(const std::string& path, bool useMap)
    {
        release();
        if (useMap)
            return mapFile(path);
        FILE* f = fopen(path.c_str(), "rb");
        if (!f)
            return false;
        fseek(f, 0, SEEK_END);
        const long n = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (n <= 0)
        {
            fclose(f);
            return false;
        }
        own_.resize((size_t)n);
        const bool ok = fread(own_.data(), 1, own_.size(), f) == own_.size();
        fclose(f);
        if (!ok)
        {
            own_.clear();
            return false;
        }
        p_ = own_.data();
        n_ = own_.size();
        return true;
    }
    const uint8_t* data() const { return p_; }
    size_t size() const { return n_; }

private:
#ifdef _WIN32
    bool mapFile(const std::string& path)
    {
        file_ = CreateFileA(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (file_ == INVALID_HANDLE_VALUE)
            return false;
        LARGE_INTEGER sz;
        if (!GetFileSizeEx(file_, &sz) || sz.QuadPart <= 0)
        {
            release();
            return false;
        }
        mapping_ = CreateFileMappingA(file_, nullptr, PAGE_READONLY, 0, 0, nullptr);
        if (!mapping_)
        {
            release();
            return false;
        }
        map_ = MapViewOfFile(mapping_, FILE_MAP_READ, 0, 0, 0);
        if (!map_)
        {
            release();
            return false;
        }
        p_ = (const uint8_t*)map_;
        n_ = (size_t)sz.QuadPart;
        return true;
    }
    void release()
    {
        if (map_)
            UnmapViewOfFile(map_);
        if (mapping_)
            CloseHandle(mapping_);
        if (file_ != INVALID_HANDLE_VALUE)
            CloseHandle(file_);
        map_ = nullptr;
        mapping_ = nullptr;
        file_ = INVALID_HANDLE_VALUE;
        own_.clear();
        p_ = nullptr;
        n_ = 0;
    }
    HANDLE file_ = INVALID_HANDLE_VALUE, mapping_ = nullptr;
#else
    bool mapFile(const std::string& path)
    {
        const int fd = ::open(path.c_str(), O_RDONLY);
        if (fd < 0)
            return false;
        struct stat st;
        if (fstat(fd, &st) != 0 || st.st_size <= 0)
        {
            close(fd);
            return false;
        }
        void* m = mmap(nullptr, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
        close(fd);
        if (m == MAP_FAILED)
            return false;
        map_ = m;
        p_ = (const uint8_t*)m;
        n_ = (size_t)st.st_size;
        return true;
    }
    void release()
    {
        if (map_)
            munmap(map_, n_);
        map_ = nullptr;
        own_.clear();
        p_ = nullptr;
        n_ = 0;
    }
#endif
    const uint8_t* p_ = nullptr;
    size_t n_ = 0;
    void* map_ = nullptr;
    std::vector<uint8_t> own_;
};

struct TileB
{
    TileHeader h;
    const uint64_t* present = nullptr;  // the block table's bitmap
    const uint32_t* rank = nullptr;     // set bits before each bitmap word
    const BlockEntry* e = nullptr;      // the entries of the blocks that are not empty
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
    const uint32_t* exits = nullptr;
    const uint32_t* comps2 = nullptr;
    const uint16_t* pieceComp2 = nullptr;
    const uint32_t* exits2 = nullptr;
    const uint16_t* pieceCoarse = nullptr;
    // the swimmers' components (with the swim links): every piece (3), the pieces without steep levels (4)
    const uint32_t* comps3 = nullptr;
    const uint16_t* pieceComp3 = nullptr;
    const uint32_t* exits3 = nullptr;
    const uint32_t* comps4 = nullptr;
    const uint16_t* pieceComp4 = nullptr;
    const uint32_t* exits4 = nullptr;
    const SwimRec* swim = nullptr;
    int tx = 0, tz = 0;
    FileBytes file;

    size_t bytes() const { return file.size(); }

    // the entry of block bi (column + row * BLOCKS), or null for an empty block
    const BlockEntry* entry(int bi) const
    {
        const uint64_t w = present[bi >> 6], bit = 1ull << (bi & 63);
        if (!(w & bit))
            return nullptr;
        return &e[rank[bi >> 6] + popcount64(w & (bit - 1))];
    }

    bool load(const std::string& path, bool useMap, std::string* err = nullptr)
    {
        if (!file.open(path, useMap))
        {
            if (err)
                *err = "cannot read " + path;
            return false;
        }
        return parse(err);
    }

    // Sets the pointers into the file and checks that every section, count and offset lies inside it, so that a
    // truncated or foreign file is refused instead of read out of bounds. The contents are covered by the crc32.
    bool parse(std::string* err)
    {
        auto fail = [&](const char* why) {
            if (err)
                *err = why;
            return false;
        };
        const uint8_t* p = file.data();
        const size_t n = file.size();
        if (n < sizeof(TileHeader))
            return fail("shorter than its header");
        memcpy(&h, p, sizeof(h));
        if (memcmp(h.magic, "NGT1", 4))
            return fail("not a tile file");
        if (h.version != VERSION)
            return fail("another format version");
        if (h.nBlocks > (uint32_t)NBLOCKS)
            return fail("block count out of range");
        if (h.tix < -32 || h.tix > 31 || h.tiz < -32 || h.tiz > 31)
            return fail("tile position out of range");
        const size_t tableOff = sizeof(TileHeader), blobOff = tableOff + blockTableBytes(h.nBlocks);
        if (blobOff + (size_t)h.blobSize != n)
            return fail("size does not match its header");
        present = (const uint64_t*)(p + tableOff);
        rank = (const uint32_t*)(p + tableOff + BITMAP_WORDS * 8);
        e = (const BlockEntry*)(p + blobOff - (size_t)h.nBlocks * sizeof(BlockEntry));
        uint32_t count = 0;
        for (int w = 0; w < BITMAP_WORDS; ++w)
        {
            if (rank[w] != count)
                return fail("block table rank mismatch");
            count += (uint32_t)popcount64(present[w]);
        }
        if (count != h.nBlocks || (present[BITMAP_WORDS - 1] >> (NBLOCKS & 63)))
            return fail("block table bitmap mismatch");
        blob = p + blobOff;
        const uint64_t B = h.blobSize;
        auto in = [&](uint64_t off, uint64_t bytes) { return off <= B && bytes <= B - off; };
        if (!in(h.piecesOff, (uint64_t)h.nPieces * sizeof(PieceRec) + ((uint64_t)h.nPieces + 1) * 4) ||
            !in(h.adjOff, (uint64_t)h.nAdj * sizeof(AdjPacked)) || !in(h.listsOff, h.listsSize) ||
            !in(h.compsOff, (uint64_t)h.nComps * 4) || !in(h.offOff, (uint64_t)h.nOff * sizeof(OffRec)) ||
            !in(h.coarseOff, (uint64_t)h.nCoarse * sizeof(CoarseRec) + ((uint64_t)h.nCoarse + 1) * 4) ||
            !in(h.cadjOff, (uint64_t)h.nCAdj * sizeof(CoarseLink)) || !in(h.pieceCoarseOff, (uint64_t)h.nPieces * 2) ||
            !in(h.exitsOff, (uint64_t)h.nExits * 8) || !in(h.exits2Off, (uint64_t)h.nExits * 8) ||
            !in(h.comps2Off, (uint64_t)h.nComps2 * 4) || !in(h.pieceComp2Off, (uint64_t)h.nPieces * 2) ||
            !in(h.exits3Off, (uint64_t)h.nExits * 8) || !in(h.exits4Off, (uint64_t)h.nExits * 8) ||
            !in(h.comps3Off, (uint64_t)h.nComps3 * 4) || !in(h.pieceComp3Off, (uint64_t)h.nPieces * 2) ||
            !in(h.comps4Off, (uint64_t)h.nComps4 * 4) || !in(h.pieceComp4Off, (uint64_t)h.nPieces * 2) ||
            !in(h.swimOff, (uint64_t)h.nSwim * sizeof(SwimRec)))
            return fail("a section lies outside the file");
        pieces = (const PieceRec*)(blob + h.piecesOff);
        adjStart = (const uint32_t*)(blob + h.piecesOff + (size_t)h.nPieces * sizeof(PieceRec));
        adj = (const AdjPacked*)(blob + h.adjOff);
        lists = blob + h.listsOff;
        comps = (const uint32_t*)(blob + h.compsOff);
        offm = (const OffRec*)(blob + h.offOff);
        coarse = (const CoarseRec*)(blob + h.coarseOff);
        cadjStart = (const uint32_t*)(blob + h.coarseOff + (size_t)h.nCoarse * sizeof(CoarseRec));
        cadj = (const CoarseLink*)(blob + h.cadjOff);
        exits = (const uint32_t*)(blob + h.exitsOff);
        comps2 = (const uint32_t*)(blob + h.comps2Off);
        pieceComp2 = (const uint16_t*)(blob + h.pieceComp2Off);
        exits2 = (const uint32_t*)(blob + h.exits2Off);
        pieceCoarse = (const uint16_t*)(blob + h.pieceCoarseOff);
        comps3 = (const uint32_t*)(blob + h.comps3Off);
        pieceComp3 = (const uint16_t*)(blob + h.pieceComp3Off);
        exits3 = (const uint32_t*)(blob + h.exits3Off);
        comps4 = (const uint32_t*)(blob + h.comps4Off);
        pieceComp4 = (const uint16_t*)(blob + h.pieceComp4Off);
        exits4 = (const uint32_t*)(blob + h.exits4Off);
        swim = (const SwimRec*)(blob + h.swimOff);
        if (adjStart[h.nPieces] > h.nAdj || cadjStart[h.nCoarse] > h.nCAdj)
            return fail("link counts out of range");
        for (uint32_t i = 0; i < h.nPieces; ++i)
        {
            const PieceRec& r = pieces[i];
            if (adjStart[i] > adjStart[i + 1] || r.x1() >= TILE_CELLS || r.z1() >= TILE_CELLS || r.compIdx() >= h.nComps ||
                pieceCoarse[i] >= h.nCoarse || (pieceComp2[i] != 0xffff && pieceComp2[i] >= h.nComps2) || pieceComp3[i] >= h.nComps3 ||
                (pieceComp4[i] != 0xffff && pieceComp4[i] >= h.nComps4))
                return fail("a piece is out of range");
        }
        for (uint32_t i = 0; i < h.nCoarse; ++i)
            if (cadjStart[i] > cadjStart[i + 1])
                return fail("a coarse node is out of range");
        for (uint32_t i = 0; i < h.nAdj; ++i)
            if ((adj[i].kind() == LK_OFFMESH || adj[i].kind() == LK_ONEWAY) && adj[i].off() >= (int)h.nOff)
                return fail("an off-mesh link is out of range");
        for (uint32_t i = 0; i < h.nAdj; ++i)
            if (adj[i].kind() == LK_SWIM && adj[i].swimIndex() >= h.nSwim)
                return fail("a swim run is out of range");
        for (uint32_t i = 0; i < h.nSwim; ++i)
            if (swim[i].line > TILE_CELLS || swim[i].lo > swim[i].hi || swim[i].hi >= TILE_CELLS || swim[i].gap < 1 || swim[i].gap > 15)
                return fail("a swim run is out of range");
        for (uint32_t i = 0; i < h.nBlocks; ++i)
        {
            const BlockEntry& be = e[i];
            const uint64_t off = be.type() == BT_GENERAL ? be.generalOffset() : be.uniformOffset();
            if (be.type() == BT_EMPTY || off >= B)
                return fail("a block entry is out of range");
            if (!be.single() && (be.ref & 0x7fffffff) + 2 > h.listsSize)
                return fail("a piece list is out of range");
        }
        tx = h.tix + 32;
        tz = h.tiz + 32;
        return true;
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
    int kind;        // 0 portal, 1 off-mesh (either way), 3 swim run (LinkKind)
    int gap = 1;     // a swim run: the cells it crosses (1: to the neighbour cell)
    const OffRec* off;
};

// piece keys: tile x << 40 | tile z << 32 | piece number
inline int64_t pieceKey(int tx, int tz, uint32_t id) { return ((int64_t)tx << 40) | ((int64_t)tz << 32) | id; }

// The heights of the levels a tile derives from the terrain: world x, y; false where there is no terrain.
class TerrainSource
{
public:
    virtual ~TerrainSource() {}
    virtual bool height(float x, float y, float& h) const = 0;
};

// The generator's and the tests' terrain: the .map files of one map read with NavGridData.h's MapHeights, all loaded
// up front so that several threads may read them.
class FileTerrain : public TerrainSource
{
public:
    void load(const std::string& dir, int map)
    {
        for (int gx = 0; gx < 64; ++gx)
            for (int gy = 0; gy < 64; ++gy)
            {
                char name[64];
                snprintf(name, sizeof(name), "/%03d%02d%02d.map", map, gx, gy);
                g_[gx][gy].load(dir + name);
            }
    }
    bool height(float x, float y, float& h) const override
    {
        const int gx = (int)(32 - x / 533.33333f), gy = (int)(32 - y / 533.33333f);
        if (gx < 0 || gy < 0 || gx > 63 || gy > 63 || !g_[gx][gy].loaded)
            return false;
        h = g_[gx][gy].height(x, y);
        return true;
    }

private:
    MapHeights g_[64][64];
};

// One map's (or transport model's) navigation grid, read-only once loaded; every thread and every instance of the map
// shares it.
struct MapData
{
    uint32_t uid = 0;  // distinguishes maps in a decode cache that serves several
    int map = 0;
    MapIndexHeader index{};
    std::unique_ptr<TileB> tiles[64][64];
    const TerrainSource* terr = nullptr;

    // Loads the tiles the map index DIR/NAME.ngm lists (NAME_AA_BB.ngt). Every tile the index lists must load and match
    // its entry (size, map, position, the .map crc), and with verify its crc32 must match and every link that crosses
    // a tile edge must name a piece of the neighbour; otherwise nothing is kept and err says why. Returns the number of
    // tiles, or -1.
    int loadIndex(const std::string& dir, const std::string& name, bool useMap, bool verify, std::string* err)
    {
        auto fail = [&](const std::string& why) {
            if (err)
                *err = why;
            for (auto& col : tiles)
                for (auto& t : col)
                    t.reset();
            return -1;
        };
        const std::string ip = dir + "/" + name + ".ngm";
        FILE* f = fopen(ip.c_str(), "rb");
        if (!f)
            return fail("no map index " + ip);
        MapIndexHeader ih;
        if (fread(&ih, sizeof(ih), 1, f) != 1 || memcmp(ih.magic, "NGM1", 4) || ih.version != VERSION || ih.nTiles > 64 * 64)
        {
            fclose(f);
            return fail("map index " + ip + " is not of format version " + std::to_string(VERSION));
        }
        std::vector<MapIndexTile> list(ih.nTiles);
        const bool ok = fread(list.data(), sizeof(MapIndexTile), list.size(), f) == list.size();
        fclose(f);
        if (!ok)
            return fail("map index " + ip + " is truncated");
        index = ih;
        int n = 0;
        for (const MapIndexTile& it : list)
        {
            if (it.tix < -32 || it.tix > 31 || it.tiz < -32 || it.tiz > 31 || tiles[it.tix + 32][it.tiz + 32])
                return fail("map index " + ip + " lists a tile out of range or twice");
            char fn[256];
            snprintf(fn, sizeof(fn), "/%s_%02d_%02d.ngt", name.c_str(), it.tix + 32, it.tiz + 32);
            const std::string tp = dir + fn;
            auto t = std::make_unique<TileB>();
            std::string why;
            if (!t->load(tp, useMap, &why))
                return fail(tp + ": " + why);
            if (t->bytes() != it.fileSize || t->h.tix != it.tix || t->h.tiz != it.tiz || t->h.mapCrc != it.mapCrc ||
                t->h.map != ih.map)
                return fail(tp + ": does not match the map index");
            if (verify)
            {
                const uint32_t c = (uint32_t)crc32(crc32(0L, Z_NULL, 0), t->file.data(), (uInt)t->bytes());
                if (c != it.crc)
                    return fail(tp + ": crc32 does not match the map index");
            }
            tiles[it.tix + 32][it.tiz + 32] = std::move(t);
            ++n;
        }
        if (verify)
        {
            std::string why;
            if (!checkLinks(why))
                return fail(why);
        }
        map = ih.map;
        return n;
    }

    // every link across a tile edge names a piece (or coarse node) of an existing neighbour
    bool checkLinks(std::string& why) const
    {
        static const int dtx[5] = { 0, -1, 1, 0, 0 }, dtz[5] = { 0, 0, 0, -1, 1 };
        for (int x = 0; x < 64; ++x)
            for (int z = 0; z < 64; ++z)
            {
                const TileB* t = tiles[x][z].get();
                if (!t)
                    continue;
                for (uint32_t i = 0; i < t->h.nAdj; ++i)
                {
                    const AdjPacked a = t->adj[i];
                    const TileB* nt = tileAt(x + dtx[a.tileCode() % 5], z + dtz[a.tileCode() % 5]);
                    if (a.tileCode() > 4 || !nt || a.nb() >= nt->h.nPieces)
                    {
                        why = "tile " + std::to_string(x) + "_" + std::to_string(z) + ": a link names a missing piece";
                        return false;
                    }
                }
                for (uint32_t i = 0; i < t->h.nCAdj; ++i)
                {
                    const int code = (int)(t->cadj[i].w0 >> 24) & 7;
                    const TileB* nt = tileAt(x + dtx[code % 5], z + dtz[code % 5]);
                    if (code > 4 || !nt || (t->cadj[i].w0 & 0xffffff) >= nt->h.nCoarse)
                    {
                        why = "tile " + std::to_string(x) + "_" + std::to_string(z) + ": a coarse link names a missing node";
                        return false;
                    }
                }
            }
        return true;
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

    const TileB* tileAt(int tx, int tz) const { return tx >= 0 && tz >= 0 && tx < 64 && tz < 64 ? tiles[tx][tz].get() : nullptr; }
    const TileB* tile(int GX, int GZ) const
    {
        if (GX < 0 || GZ < 0)
            return nullptr;
        return tileAt(GX / TILE_CELLS, GZ / TILE_CELLS);
    }
    // the tile under world x, y exists (the map has grid data there)
    bool hasTile(float x, float y) const
    {
        const double X = y / CELL + GOFF, Z = x / CELL + GOFF;
        return X >= 0 && Z >= 0 && tile((int)X, (int)Z) != nullptr;
    }

    // ------------------------------------------------------------ the piece graph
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
    // off-mesh link, no run; kind 3: a swim run)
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
            l.kind = ((c.w0 >> 30) & 1) ? LK_SWIM : (int)(c.w0 >> 29) & 1;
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
            if (l.kind == LK_OFFMESH || l.kind == LK_ONEWAY)
            {
                l.kind = 1;
                l.off = &t->offm[a.off()];
                l.orient = 0;
                l.line = l.lo = l.hi = 0;
                f(l);
                continue;
            }
            l.orient = (l.dir == 0 || l.dir == 2) ? 0 : 1;
            if (l.kind == LK_SWIM)
            {
                // its own line and run: it may cross inside the piece's rectangle
                const SwimRec& sr = t->swim[a.swimIndex()];
                l.line = (l.orient == 0 ? X0 : Z0) + sr.line;
                l.lo = (l.orient == 0 ? Z0 : X0) + sr.lo;
                l.hi = (l.orient == 0 ? Z0 : X0) + sr.hi;
                l.gap = sr.gap;
                f(l);
                continue;
            }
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

// The decoded blocks a search reads. A block get() returns stays valid until the generation changes, which it does at
// the latest at the next beginQuery.
class BlockCache
{
public:
    virtual ~BlockCache() {}
    virtual void beginQuery() = 0;
    virtual void endQuery() {}
    // key: the map's uid << 42 | the block's key
    virtual DecBlock* get(const TileB* t, const BlockEntry* be, const uint8_t* pay, int64_t key) = 0;
    virtual void decodeHeightsOf(DecBlock* d) = 0;
    uint64_t generation = 1;
    long decodes = 0, heightDecodes = 0;
    long lookups = 0;  // get() calls; lookups - decodes are the hits
};

inline void decodeBlock(const TileB* t, const BlockEntry* be, const uint8_t* pay, DecBlock& d)
{
    if (be->type() == BT_GENERAL)
        decodeGeneral(pay, t->h.hbase, d);
    else
        decodeSheet(pay, t->h.hbase, d);
}

// One thread's cache: an open-addressing table over a pool of blocks that is emptied as a whole when a query starts
// with more than maxBlocks decoded.
class LocalCache : public BlockCache
{
public:
    explicit LocalCache(size_t maxBlocks) : keys_(16384, -1), vals_(16384, nullptr), max_(maxBlocks) {}
    void beginQuery() override
    {
        if (used_ > max_)
            clear();
    }
    void clear()
    {
        std::fill(keys_.begin(), keys_.end(), -1);
        used_ = 0;
        ++generation;
    }
    size_t used() const { return used_; }
    DecBlock* get(const TileB* t, const BlockEntry* be, const uint8_t* pay, int64_t key) override
    {
        ++lookups;
        size_t m = keys_.size() - 1, h = slot(key, m);
        while (keys_[h] != -1)
        {
            if (keys_[h] == key)
                return vals_[h];
            h = (h + 1) & m;
        }
        if (used_ >= keys_.size() / 2)
        {
            std::vector<int64_t> ok = keys_;
            std::vector<DecBlock*> ov = vals_;
            keys_.assign(ok.size() * 2, -1);
            vals_.assign(ok.size() * 2, nullptr);
            m = keys_.size() - 1;
            for (size_t i = 0; i < ok.size(); ++i)
                if (ok[i] != -1)
                {
                    size_t g = slot(ok[i], m);
                    while (keys_[g] != -1)
                        g = (g + 1) & m;
                    keys_[g] = ok[i];
                    vals_[g] = ov[i];
                }
            h = slot(key, m);
            while (keys_[h] != -1)
                h = (h + 1) & m;
        }
        if (used_ >= pool_.size())
            pool_.emplace_back();
        DecBlock* d = &pool_[used_++];
        decodeBlock(t, be, pay, *d);
        ++decodes;
        keys_[h] = key;
        vals_[h] = d;
        return d;
    }
    void decodeHeightsOf(DecBlock* d) override
    {
        decodeHeights(*d);
        ++heightDecodes;
    }

private:
    static size_t slot(int64_t key, size_t mask) { return (size_t)(key * 0x9E3779B97F4A7C15ull) >> 40 & mask; }
    std::deque<DecBlock> pool_;
    std::vector<int64_t> keys_;
    std::vector<DecBlock*> vals_;
    size_t used_ = 0, max_;
};

// One cache for all threads: shards of decoded blocks, each emptied as a whole when it holds more than its share of
// maxBlocks. A thread pins every block it reads until its query ends, so a block another thread drops stays valid.
class SharedCache
{
public:
    explicit SharedCache(size_t maxBlocks) : perShard_(std::max<size_t>(1, maxBlocks / SHARDS)) {}
    std::shared_ptr<DecBlock> find(int64_t key)
    {
        Shard& s = shard(key);
        std::lock_guard<std::mutex> g(s.mu);
        const auto it = s.map.find(key);
        return it == s.map.end() ? nullptr : it->second;
    }
    // stores d under key unless another thread stored one first; returns the stored one
    std::shared_ptr<DecBlock> insert(int64_t key, std::shared_ptr<DecBlock> d)
    {
        Shard& s = shard(key);
        std::lock_guard<std::mutex> g(s.mu);
        const auto it = s.map.find(key);
        if (it != s.map.end())
            return it->second;
        if (s.map.size() >= perShard_)
            s.map.clear();
        s.map.emplace(key, d);
        return d;
    }
    void decodeHeightsOf(DecBlock* d)
    {
        std::lock_guard<std::mutex> g(hmu_[((uintptr_t)d >> 6) % SHARDS]);
        if (!d->heightsDone.load(std::memory_order_acquire))
            decodeHeights(*d);
    }
    size_t size()
    {
        size_t n = 0;
        for (Shard& s : shards_)
        {
            std::lock_guard<std::mutex> g(s.mu);
            n += s.map.size();
        }
        return n;
    }

private:
    static const int SHARDS = 64;
    struct Shard
    {
        std::mutex mu;
        std::unordered_map<int64_t, std::shared_ptr<DecBlock>> map;
    };
    Shard& shard(int64_t key) { return shards_[((uint64_t)key * 0x9E3779B97F4A7C15ull) >> 58]; }
    Shard shards_[SHARDS];
    std::mutex hmu_[SHARDS];
    size_t perShard_;
};

// A thread's handle on the shared cache: the blocks of the current query, pinned.
class SharedCacheClient : public BlockCache
{
public:
    explicit SharedCacheClient(SharedCache& c) : c_(c) {}
    void beginQuery() override { release(); }
    void endQuery() override { release(); }
    DecBlock* get(const TileB* t, const BlockEntry* be, const uint8_t* pay, int64_t key) override
    {
        ++lookups;
        const auto it = local_.find(key);
        if (it != local_.end())
            return it->second;
        std::shared_ptr<DecBlock> d = c_.find(key);
        if (!d)
        {
            d = std::make_shared<DecBlock>();
            decodeBlock(t, be, pay, *d);
            ++decodes;
            d = c_.insert(key, d);
        }
        pins_.push_back(d);
        local_.emplace(key, d.get());
        return d.get();
    }
    void decodeHeightsOf(DecBlock* d) override
    {
        c_.decodeHeightsOf(d);
        ++heightDecodes;
    }

private:
    void release()
    {
        if (pins_.empty())
            return;
        pins_.clear();
        local_.clear();
        ++generation;
    }
    SharedCache& c_;
    std::vector<std::shared_ptr<DecBlock>> pins_;
    std::unordered_map<int64_t, DecBlock*> local_;
};

// A thread's view of one map through a decode cache: the cell accessor the search uses.
class View
{
public:
    View(const MapData& md, BlockCache& c) : map(md), cache(c) {}
    const MapData& map;
    BlockCache& cache;
    long heightLookups = 0;

    void beginQuery()
    {
        cache.beginQuery();
        if (gen_ != cache.generation)
        {
            for (BlockSlot& b : bslot_)
                b.key = -1;
            gen_ = cache.generation;
        }
    }
    void endQuery() { cache.endQuery(); }

    CellRef cell(int GX, int GZ)
    {
        CellRef r;
        if (GX < 0 || GZ < 0)
            return r;
        const int GBX = GX >> 4, GBZ = GZ >> 4;
        const int64_t key = ((int64_t)GBX << 20) | GBZ;
        BlockSlot& bs = bslot_[(GBX * 7 + GBZ) & 63];
        r.c = (GX & 15) + ((GZ & 15) << 4);
        if (bs.key != key)
        {
            bs.key = key;
            bs.be = nullptr;
            bs.db = nullptr;
            bs.pay = nullptr;
            bs.multiArea = false;
            bs.t = map.tile(GX, GZ);
            if (bs.t)
            {
                const BlockEntry* be = bs.t->entry((GBX % BLOCKS) + (GBZ % BLOCKS) * BLOCKS);
                switch (be ? be->type() : (uint32_t)BT_EMPTY)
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
    // the component tables: bit 0 without steep levels (a filter that excludes them), bit 1 with the swim links (a
    // filter that includes NAV_WATER)
    enum CompTable { CT_ALL = 0, CT_NOSTEEP = 1, CT_SWIM = 2, CT_SWIM_NOSTEEP = 3 };
    static int compTable(bool noSteep, bool swim) { return (noSteep ? CT_NOSTEEP : 0) | (swim ? CT_SWIM : 0); }
    static uint32_t compOfPiece(const TileB* t, uint32_t id, int table)
    {
        uint16_t i;
        switch (table)
        {
        case CT_ALL: return t->comps[t->pieces[id].compIdx()];
        case CT_NOSTEEP: i = t->pieceComp2[id]; return i == 0xffff ? NO_COMP : t->comps2[i];
        case CT_SWIM: return t->comps3[t->pieceComp3[id]];
        default: i = t->pieceComp4[id]; return i == 0xffff ? NO_COMP : t->comps4[i];
        }
    }
    uint32_t comp(const CellRef& r, int k, int table = CT_ALL) const { return compOfPiece(r.t, pieceId(r, k), table); }
    // a path from component a to component b exists: the same, or a one-way link from a to b (in the given table's
    // components)
    static bool reaches(const CellRef& r, uint32_t a, uint32_t b, int table = CT_ALL)
    {
        if (a == b)
            return a != NO_COMP;
        const uint32_t* x = table == CT_ALL ? r.t->exits : table == CT_NOSTEEP ? r.t->exits2 : table == CT_SWIM ? r.t->exits3 : r.t->exits4;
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
            if (!d->heightsDone.load(std::memory_order_acquire))
                cache.decodeHeightsOf(d);
            t = d->t[(r.db ? r.k0 : r.c) + k];
        }
        if (std::isnan(t))
        {
            ++heightLookups;
            const float wy = (float)((GX - GOFF + 0.5) * CELL), wx = (float)((GZ - GOFF + 0.5) * CELL);
            float h = 0;
            if (map.terr)
                map.terr->height(wx, wy, h);
            t = h;
        }
        return t;
    }
    float height(int GX, int GZ, int k)
    {
        const CellRef r = cell(GX, GZ);
        return height(GX, GZ, r, k);
    }

private:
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
    DecBlock* decoded(const TileB* t, const BlockEntry* be, const uint8_t* pay, int64_t key)
    {
        return cache.get(t, be, pay, ((int64_t)map.uid << 42) | key);
    }
    BlockSlot bslot_[64];
    uint64_t gen_ = 0;
};

inline int toG(double world) { return (int)floor(world / CELL) + GOFF; }
inline double fromG(double g) { return (g - GOFF) * CELL; }
}
