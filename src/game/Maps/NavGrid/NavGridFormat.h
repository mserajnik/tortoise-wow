// The navigation grid's file format. One file per tile (magic "NGT1", NavGridFormat::VERSION), 2000 x 2000 own cells
// of 533.33333 / 2000 yd in 125 x 125 blocks of 16 x 16 cells: a block is empty, uniform (one level per cell, one area,
// terrain heights, every inside link), a sheet (one level per cell, every inside link, areas and heights stored) or
// general (everything stored, bit-packed). Links are stored for the west and south only (east and north are the
// neighbours' links back); a uniform or sheet block stores its side cells' links only for a side that is not simple
// (all 16 linked to the neighbour cell's level 0).
// The block table is sparse: a bitmap of the blocks that are not empty, the number of set bits before each 64-bit word,
// and an entry for each block that is not empty, in block order.
// The search graph is per tile: pieces are rectangles of one fully linked sheet of levels (convex by construction) of
// up to 256 cells a side (NavGridPieces.h); every piece has its links stored, per portal (a run of linked cell pairs
// along a shared side, inside the tile or across its edge) and per off-mesh link (offmesh.txt or a spawn exit). A
// block's entry names its only piece, or a list of the pieces that cover its cells; a level of a cell with several
// levels carries its index in that list. Above the pieces, a coarse level per 64 x 64-cell cluster, and four component
// numbers per piece (with and without steep levels, each without and with the swim links). One map index per map
// (magic "NGM1") lists the tiles.
// Swim links (format 3) join levels under water that the walk rules leave apart: a swimmer rises from a level within
// the water column, crosses to the neighbour cell and sinks onto its level, or steps out onto the shore. They are stored
// per piece as runs along a shared side, as the portals are, with their own kind, and only a filter that includes
// NAV_WATER takes them; the cells keep the walk links only.
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace NavGrid
{
static const int TILE_CELLS = 2000;
static const int BLOCK = 16;
static const int BLOCKS = TILE_CELLS / BLOCK;  // 125
static const int NBLOCKS = BLOCKS * BLOCKS;
static const double CELL = 533.33333333 / TILE_CELLS;
static const float HQ = 32.0f;
static const int PIECE_CAP = 256;
// the format's version: a reader refuses tiles and indexes of another version (2: the sparse block table; 3: the swim
// links and the swimmers' components)
static const uint32_t VERSION = 3;
// the sparse block table: a bitmap of the blocks that are not empty, then the set bits before each of its words
static const int BITMAP_WORDS = (NBLOCKS + 63) / 64;  // 245
inline size_t blockTableBytes(uint32_t nBlocks)
{
    const size_t rank = (BITMAP_WORDS * 4 + 7) & ~(size_t)7;
    return BITMAP_WORDS * 8 + rank + (size_t)nBlocks * 8;
}

enum BlockType : uint32_t { BT_EMPTY = 0, BT_UNIFORM = 1, BT_GENERAL = 2, BT_SHEET = 3 };

// entry word as format 3: bits 0-1 type, 2-5 area (uniform), 6 west simple, 7 south simple, 8-31 payload offset / 4
// (uniform and sheet), or 2-31 payload offset (general).
// ref: bit 31 clear: the piece of every level of the block; set: bits 0-30 the byte offset of the block's piece list
// in the tile's list region (u16 count, then the pieces as u16 or u32 by the header's flag)
struct BlockEntry
{
    uint32_t w;
    uint32_t ref;
    uint32_t type() const { return w & 3; }
    uint32_t area() const { return (w >> 2) & 15; }
    bool westSimple() const { return w & 64; }
    bool southSimple() const { return w & 128; }
    uint32_t uniformOffset() const { return (w >> 8) << 2; }
    uint32_t generalOffset() const { return w >> 2; }
    bool single() const { return !(ref >> 31); }
};

inline uint8_t groupOf(uint8_t area)
{
    switch (area)
    {
    case 1: case 2: return 0;
    case 3: case 4: return 1;
    case 5: return 2;
    case 6: return 3;
    case 7: return 4;
    case 8: return 5;
    default: return 6;
    }
}

// a piece: x0 11 bits, z0 11, w-1 8, h-1 8, group 7, component index 16 (into the tile's component table)
struct PieceRec
{
    uint64_t v;
    int x0() const { return (int)(v & 2047); }
    int z0() const { return (int)((v >> 11) & 2047); }
    int x1() const { return x0() + (int)((v >> 22) & 255); }
    int z1() const { return z0() + (int)((v >> 30) & 255); }
    uint8_t group() const { return (uint8_t)((v >> 38) & 127); }
    uint32_t compIdx() const { return (uint32_t)((v >> 45) & 65535); }
    bool contains(int i, int j) const { return i >= x0() && i <= x1() && j >= z0() && j <= z1(); }
    static PieceRec make(int x0, int z0, int x1, int z1, uint8_t group, uint32_t ci)
    {
        PieceRec p;
        p.v = (uint64_t)x0 | (uint64_t)z0 << 11 | (uint64_t)(x1 - x0) << 22 | (uint64_t)(z1 - z0) << 30 | (uint64_t)(group & 127) << 38 |
              (uint64_t)(ci & 65535) << 45;
        return p;
    }
};

// the link kinds: a portal (a run of walk-linked cell pairs), an off-mesh link both ways or one way, a swim run (a run of
// swim-linked cell pairs along a shared side, taken only by a filter that includes NAV_WATER)
enum LinkKind { LK_PORTAL = 0, LK_OFFMESH = 1, LK_ONEWAY = 2, LK_SWIM = 3 };

// a link of a piece: neighbour piece id 22 bits, tile code 3 (0 this tile, 1 -x, 2 +x, 3 -z, 4 +z), dir 2 (the
// crossing's direction, Recast's: 0 -x, 1 +z, 2 +x, 3 -z), kind 2 (LinkKind), lo 11, hi 11 (the run along
// the side, tile-local cells; for an off-mesh link lo is its index in the tile's off-mesh table), group 7 (the
// neighbour's)
struct AdjRec
{
    uint64_t v;
    uint32_t nb() const { return (uint32_t)(v & 0x3fffff); }
    int tileCode() const { return (int)((v >> 22) & 7); }
    int dir() const { return (int)((v >> 25) & 3); }
    int kind() const { return (int)((v >> 27) & 3); }
    int lo() const { return (int)((v >> 29) & 2047); }
    int hi() const { return (int)((v >> 40) & 2047); }
    uint8_t group() const { return (uint8_t)((v >> 51) & 127); }
    // a swim run keeps, in place of hi and the group, its length minus one (8 bits), its gap (4 bits: the cells it
    // crosses, 1 for the neighbour cell) and its boundary line (11 bits, tile-local: the line x or z = line next to the
    // cell it starts from); a swim pair may cross inside the piece's rectangle (the piece's level there is another
    // level of the cell)
    int swimHi() const { return lo() + (int)((v >> 40) & 255); }
    int swimGap() const { return (int)((v >> 48) & 15); }
    int swimLine() const { return (int)((v >> 52) & 2047); }
    static AdjRec makeSwim(uint32_t nb, int tileCode, int dir, int line, int lo, int hi, int gap)
    {
        AdjRec a;
        a.v = (uint64_t)(nb & 0x3fffff) | (uint64_t)tileCode << 22 | (uint64_t)dir << 25 | (uint64_t)LK_SWIM << 27 | (uint64_t)lo << 29 |
              (uint64_t)((hi - lo) & 255) << 40 | (uint64_t)(gap & 15) << 48 | (uint64_t)(line & 2047) << 52;
        return a;
    }
    static AdjRec make(uint32_t nb, int tileCode, int dir, int kind, int lo, int hi, uint8_t group)
    {
        AdjRec a;
        a.v = (uint64_t)(nb & 0x3fffff) | (uint64_t)tileCode << 22 | (uint64_t)dir << 25 | (uint64_t)kind << 27 | (uint64_t)lo << 29 |
              (uint64_t)hi << 40 | (uint64_t)(group & 127) << 51;
        return a;
    }
};

// a swim run (tile-local cells of the tile whose piece holds the link): the boundary line next to the cells it starts
// from (x = line for a crossing along x, z = line along z), the run along it, inclusive, and the cells it crosses (1:
// to the neighbour cell; more: straight across cells without a level the swimmer could stop on)
struct SwimRec
{
    uint16_t line, lo, hi, gap;
};

// an off-mesh link from a level to a level (global cells)
struct OffRec
{
    int32_t aGX, aGZ, bGX, bGZ;
    uint8_t ak, bk, pad[2];
};

// a link as the file stores it (6 bytes): neighbour 22 bits, tile code 3, dir 2, kind 2, the run's start relative to
// the piece's side 8 bits, its length minus one 8 bits (for an off-mesh link: its index in the tile's table); a swim run
// keeps in place of the run (and the 3 bits above it) its index in the tile's swim table, 19 bits
struct AdjPacked
{
    uint16_t w[3];
    uint64_t v() const { return (uint64_t)w[0] | (uint64_t)w[1] << 16 | (uint64_t)w[2] << 32; }
    uint32_t nb() const { return (uint32_t)(v() & 0x3fffff); }
    int tileCode() const { return (int)((v() >> 22) & 7); }
    int dir() const { return (int)((v() >> 25) & 3); }
    int kind() const { return (int)((v() >> 27) & 3); }
    int off() const { return (int)((v() >> 29) & 255); }
    int len() const { return (int)((v() >> 37) & 255); }
    uint32_t swimIndex() const { return (uint32_t)((v() >> 29) & 0x7ffff); }
    static AdjPacked makeSwim(uint32_t nb, int code, int dir, uint32_t index)
    {
        const uint64_t x = (uint64_t)(nb & 0x3fffff) | (uint64_t)code << 22 | (uint64_t)dir << 25 | (uint64_t)LK_SWIM << 27 |
                           (uint64_t)(index & 0x7ffff) << 29;
        AdjPacked a;
        a.w[0] = (uint16_t)x;
        a.w[1] = (uint16_t)(x >> 16);
        a.w[2] = (uint16_t)(x >> 32);
        return a;
    }
    static AdjPacked make(uint32_t nb, int code, int dir, int kind, int off, int len)
    {
        const uint64_t x = (uint64_t)(nb & 0x3fffff) | (uint64_t)code << 22 | (uint64_t)dir << 25 | (uint64_t)kind << 27 |
                           (uint64_t)(off & 255) << 29 | (uint64_t)(len & 255) << 37;
        AdjPacked a;
        a.w[0] = (uint16_t)x;
        a.w[1] = (uint16_t)(x >> 16);
        a.w[2] = (uint16_t)(x >> 32);
        return a;
    }
};

struct TileHeader
{
    char magic[4];
    int32_t map, tix, tiz;
    float hbase;
    uint32_t blobSize;
    uint32_t nPieces, piecesOff;   // PieceRec[nPieces], then u32 adjStart[nPieces + 1]
    uint32_t nAdj, adjOff;         // AdjPacked[nAdj]
    uint32_t listsOff, listsSize;  // the blocks' piece lists
    uint32_t nComps, compsOff;     // u32 component numbers
    uint32_t nOff, offOff;         // OffRec[nOff]
    uint32_t flags;                // bit 0: piece lists hold u16
    uint32_t version;              // VERSION
    uint32_t nCoarse, coarseOff;   // CoarseRec[nCoarse], then u32 cadjStart[nCoarse + 1]
    uint32_t nCAdj, cadjOff;       // CoarseLink[nCAdj]
    uint32_t pieceCoarseOff;       // u16 per piece: its coarse node
    uint32_t mapCrc;               // crc32 of the server's .map file the derived heights come from (0: none)
    uint32_t nExits, exitsOff;     // the map's one-way links as component pairs (u32 from, u32 to)
    uint32_t exits2Off;            // the same pairs in the second component numbers (nExits pairs)
    uint32_t nComps2, comps2Off;   // the component numbers without steep levels, u32
    uint32_t pieceComp2Off;        // u16 per piece: its index in that table
    uint32_t nBlocks;              // entries in the block table (the blocks that are not empty)
    uint32_t pad;
    // the swimmers' components (with the swim links): all levels, and without steep levels (u32 numbers; per piece a
    // u16 index into its table, 0xffff for a steep piece in the second), and the one-way links' pairs in both
    uint32_t nComps3, comps3Off, pieceComp3Off;
    uint32_t nComps4, comps4Off, pieceComp4Off;
    uint32_t exits3Off, exits4Off;
    uint32_t nSwim, swimOff;       // SwimRec[nSwim]
};

// the map index (NAME.ngm): the header, then one entry per tile file NAME_AA_BB.ngt (AA = tix + 32, BB = tiz + 32)
struct MapIndexHeader
{
    char magic[4];       // "NGM1"
    uint32_t version;    // VERSION
    int32_t map;         // the map id, or a transport model's display id
    uint32_t nTiles;
    uint32_t quant;      // the steep quantization's block size (0: exact)
    uint32_t pieceCap, cluster;
    uint32_t flags;      // bit 0: a transport model's grid (model coordinates)
    uint64_t levels, pieces;
    uint32_t components, components2;
    uint32_t offMeshLines, offMeshLinks;
    uint32_t components3, components4;  // the swimmers' components (with and without steep levels)
};
struct MapIndexTile
{
    int32_t tix, tiz;
    uint32_t fileSize, crc;  // crc32 of the whole tile file
    uint32_t mapCrc;         // as the tile's header
    uint32_t reserved;
};

// a coarse link: w0 neighbour coarse number 24 bits, tile code 3 (bits 24-26), dir 2 (27-28), kind 1 (29: off-mesh),
// swim 1 (30: the link is a swim run, taken only by a filter that includes NAV_WATER);
// w1 the longest portal (or swim) run between the two nodes: line 11 bits (tile-local), lo 11, length minus one 9
struct CoarseLink
{
    uint32_t w0, w1;
};

// the coarse level: per cluster of 64 x 64 cells (by a piece's lower corner), the connected sets of its pieces; a node
// keeps the area-weighted centre of its pieces and the union of their groups
static const int CLUSTER = 64;
struct CoarseRec
{
    uint16_t cx, cz;  // tile-local cell of the centre
    uint8_t group, pad[3];
};

struct BitWriter
{
    std::vector<uint8_t> out;
    uint64_t acc = 0;
    int n = 0;
    void put(uint32_t v, int bits)
    {
        if (!bits)
            return;
        acc |= (uint64_t)v << n;
        n += bits;
        while (n >= 8)
        {
            out.push_back((uint8_t)acc);
            acc >>= 8;
            n -= 8;
        }
    }
    void flush()
    {
        if (n > 0)
            out.push_back((uint8_t)acc);
        acc = 0;
        n = 0;
    }
};

struct BitReader
{
    const uint8_t* p;
    uint64_t acc = 0;
    int n = 0;
    explicit BitReader(const uint8_t* b) : p(b) {}
    uint32_t get(int bits)
    {
        if (!bits)
            return 0;
        while (n < bits)
        {
            acc |= (uint64_t)(*p++) << n;
            n += 8;
        }
        const uint32_t v = (uint32_t)(acc & ((1ull << bits) - 1));
        acc >>= bits;
        n -= bits;
        return v;
    }
};

inline int bitsFor(int values)  // bits to code 0..values-1
{
    int b = 0;
    while ((1 << b) < values)
        ++b;
    return b;
}

static const uint8_t kBitsFor[257] = {
#define B9B(n) (uint8_t)((n) <= 1 ? 0 : (n) <= 2 ? 1 : (n) <= 4 ? 2 : (n) <= 8 ? 3 : (n) <= 16 ? 4 : (n) <= 32 ? 5 : (n) <= 64 ? 6 : (n) <= 128 ? 7 : 8)
    B9B(0), B9B(1), B9B(2), B9B(3), B9B(4), B9B(5), B9B(6), B9B(7), B9B(8), B9B(9), B9B(10), B9B(11), B9B(12), B9B(13), B9B(14), B9B(15), B9B(16),
    B9B(17), B9B(18), B9B(19), B9B(20), B9B(21), B9B(22), B9B(23), B9B(24), B9B(25), B9B(26), B9B(27), B9B(28), B9B(29), B9B(30), B9B(31), B9B(32),
    B9B(33), B9B(34), B9B(35), B9B(36), B9B(37), B9B(38), B9B(39), B9B(40), B9B(41), B9B(42), B9B(43), B9B(44), B9B(45), B9B(46), B9B(47), B9B(48),
    B9B(49), B9B(50), B9B(51), B9B(52), B9B(53), B9B(54), B9B(55), B9B(56), B9B(57), B9B(58), B9B(59), B9B(60), B9B(61), B9B(62), B9B(63), B9B(64),
    B9B(65), B9B(66), B9B(67), B9B(68), B9B(69), B9B(70), B9B(71), B9B(72), B9B(73), B9B(74), B9B(75), B9B(76), B9B(77), B9B(78), B9B(79), B9B(80),
    B9B(81), B9B(82), B9B(83), B9B(84), B9B(85), B9B(86), B9B(87), B9B(88), B9B(89), B9B(90), B9B(91), B9B(92), B9B(93), B9B(94), B9B(95), B9B(96),
    B9B(97), B9B(98), B9B(99), B9B(100), B9B(101), B9B(102), B9B(103), B9B(104), B9B(105), B9B(106), B9B(107), B9B(108), B9B(109), B9B(110), B9B(111), B9B(112),
    B9B(113), B9B(114), B9B(115), B9B(116), B9B(117), B9B(118), B9B(119), B9B(120), B9B(121), B9B(122), B9B(123), B9B(124), B9B(125), B9B(126), B9B(127), B9B(128),
    B9B(129), B9B(130), B9B(131), B9B(132), B9B(133), B9B(134), B9B(135), B9B(136), B9B(137), B9B(138), B9B(139), B9B(140), B9B(141), B9B(142), B9B(143), B9B(144),
    B9B(145), B9B(146), B9B(147), B9B(148), B9B(149), B9B(150), B9B(151), B9B(152), B9B(153), B9B(154), B9B(155), B9B(156), B9B(157), B9B(158), B9B(159), B9B(160),
    B9B(161), B9B(162), B9B(163), B9B(164), B9B(165), B9B(166), B9B(167), B9B(168), B9B(169), B9B(170), B9B(171), B9B(172), B9B(173), B9B(174), B9B(175), B9B(176),
    B9B(177), B9B(178), B9B(179), B9B(180), B9B(181), B9B(182), B9B(183), B9B(184), B9B(185), B9B(186), B9B(187), B9B(188), B9B(189), B9B(190), B9B(191), B9B(192),
    B9B(193), B9B(194), B9B(195), B9B(196), B9B(197), B9B(198), B9B(199), B9B(200), B9B(201), B9B(202), B9B(203), B9B(204), B9B(205), B9B(206), B9B(207), B9B(208),
    B9B(209), B9B(210), B9B(211), B9B(212), B9B(213), B9B(214), B9B(215), B9B(216), B9B(217), B9B(218), B9B(219), B9B(220), B9B(221), B9B(222), B9B(223), B9B(224),
    B9B(225), B9B(226), B9B(227), B9B(228), B9B(229), B9B(230), B9B(231), B9B(232), B9B(233), B9B(234), B9B(235), B9B(236), B9B(237), B9B(238), B9B(239), B9B(240),
    B9B(241), B9B(242), B9B(243), B9B(244), B9B(245), B9B(246), B9B(247), B9B(248), B9B(249), B9B(250), B9B(251), B9B(252), B9B(253), B9B(254), B9B(255), B9B(256),
#undef B9B
};

// one stored height, as the encoder writes it; pred is the prediction
inline float readHeight(const uint8_t*& hb, float pred, float hbase)
{
    const int8_t q = (int8_t)*hb++;
    if (q != -128)
        return roundf(pred * HQ) / HQ + q / HQ;
    int16_t a;
    memcpy(&a, hb, 2);
    hb += 2;
    if (a != -32768)
        return hbase + a / HQ;
    float v;
    memcpy(&v, hb, 4);
    hb += 4;
    return v;
}

// General block payload: u8 P (area palette), u8 flags, u8 nEsc, u8 bits of a level's piece index, u8 pal[P], level
// counts (2, 4 or 8 bits per cell by flags bits 2-3), u8 esc[nEsc], u16 bitBytes, bitstream (per level in cell order:
// area index, the piece index in the block's list when its cell holds more than one level, derived bit when mixed,
// west link, south link), heights.
// Sheet payload: u16 body offset, u16 0, the side links of the sides that are not simple (16 bytes each), then the body
// (4-aligned): u8 P, u8 flags, u16 0, u8 pal[P], area bits (256 x bitsFor(P), whole bytes), derived bits (32 bytes when
// mixed), heights. Uniform payload: the side links of the sides that are not simple.
// Heights: per stored level in cell order a signed byte, the difference in 1/32 yd to the prediction (the linked west
// level's height, else the linked south level's, else the previous stored height, else hbase); -128 escapes to an
// int16 from hbase in 1/32 yd, and int16 -32768 to a float.
enum GenFlags : uint8_t { GF_ANY_DERIVED = 1, GF_ANY_EXPLICIT = 2 };

struct SheetBody
{
    uint8_t P, flags;
    const uint8_t* pal;
    const uint8_t* areaBits;
    const uint8_t* derivedBits;
    const uint8_t* heights;
};
inline int bitsForN(int values)
{
    int b = 0;
    while ((1 << b) < values)
        ++b;
    return b;
}
inline SheetBody parseSheet(const uint8_t* pay)
{
    uint16_t off;
    memcpy(&off, pay, 2);
    const uint8_t* p = pay + off;
    SheetBody b;
    b.P = p[0];
    b.flags = p[1];
    p += 4;
    b.pal = p;
    p += b.P;
    b.areaBits = p;
    p += (BLOCK * BLOCK * bitsForN(b.P) + 7) / 8;
    const bool mixed = (b.flags & GF_ANY_DERIVED) && (b.flags & GF_ANY_EXPLICIT);
    b.derivedBits = mixed ? p : nullptr;
    if (mixed)
        p += 32;
    b.heights = p;
    return b;
}

struct DecBlock
{
    bool sheet = false;
    uint16_t cellStart[BLOCK * BLOCK + 1];
    std::vector<float> t;
    std::vector<uint8_t> area, west, south, derived;
    std::vector<uint16_t> pidx;  // index in the block's piece list (multi-level cells)
    // set once the heights are decoded; a block a shared cache holds is read by several threads
    std::atomic<bool> heightsDone{ false };
    const uint8_t* hsrc = nullptr;
    float hbase = 0;
};

// the heights of a decoded block (general or sheet), from its stored stream
// The heights of a block's stored levels, in cell order, coded against a prediction: the plane through the linked
// west, south and south-west levels when all three are stored, else the west one, else the south one, else the
// previous stored height, else hbase. Per level a 4-bit code (the difference in 1/32 yd plus 7, for -7 to 7), 15
// escaping to the escape bytes: a signed byte for -127 to 127, else -128 and an int16 from hbase, or -128, -32768 and
// a float. Layout: u16 bytes of codes, the codes (two per byte, low first), the escape bytes. The encoder and the
// decoder run this one function, so they cannot predict differently.
template <bool WRITE>
inline void codeHeights(DecBlock& d, const float* truth, std::vector<uint8_t>* out)
{
    std::vector<uint8_t> nib, esc;
    const uint8_t* nb = nullptr;
    const uint8_t* eb = nullptr;
    if (!WRITE)
    {
        uint16_t n;
        memcpy(&n, d.hsrc, 2);
        nb = d.hsrc + 2;
        eb = nb + n;
    }
    int ni = 0;
    float prev = 0;
    bool havePrev = false;
    for (int c = 0; c < BLOCK * BLOCK; ++c)
    {
        const int ci = c & (BLOCK - 1), cj = c >> 4;
        for (int k = d.cellStart[c]; k < d.cellStart[c + 1]; ++k)
        {
            if (d.derived[k])
            {
                d.t[k] = NAN;
                continue;
            }
            float w = NAN, so = NAN, sw = NAN;
            if (ci > 0 && d.west[k] != 0xff)
                w = d.t[d.cellStart[c - 1] + d.west[k]];
            if (cj > 0 && d.south[k] != 0xff)
            {
                const int sk = d.cellStart[c - BLOCK] + d.south[k];
                so = d.t[sk];
                if (ci > 0 && d.west[sk] != 0xff)
                    sw = d.t[d.cellStart[c - BLOCK - 1] + d.west[sk]];
            }
            float pred;
            if (!std::isnan(w) && !std::isnan(so) && !std::isnan(sw))
                pred = w + so - sw;
            else if (!std::isnan(w))
                pred = w;
            else if (!std::isnan(so))
                pred = so;
            else
                pred = havePrev ? prev : d.hbase;
            const long pq = lroundf(pred * HQ);
            float v;
            if (WRITE)
            {
                const long q = lroundf(truth[k] * HQ) - pq;
                if (q >= -7 && q <= 7)
                {
                    nib.push_back((uint8_t)(q + 7));
                    v = (pq + q) / HQ;
                }
                else
                {
                    nib.push_back(15);
                    if (q >= -127 && q <= 127)
                    {
                        esc.push_back((uint8_t)(int8_t)q);
                        v = (pq + q) / HQ;
                    }
                    else
                    {
                        esc.push_back(0x80);
                        const long a2 = lroundf((truth[k] - d.hbase) * HQ);
                        if (a2 > -32768 && a2 < 32768)
                        {
                            const int16_t a16 = (int16_t)a2;
                            esc.push_back((uint8_t)a16);
                            esc.push_back((uint8_t)((uint16_t)a16 >> 8));
                            v = d.hbase + a16 / HQ;
                        }
                        else
                        {
                            esc.push_back(0x00);
                            esc.push_back(0x80);
                            const uint8_t* fb = (const uint8_t*)&truth[k];
                            esc.insert(esc.end(), fb, fb + 4);
                            v = truth[k];
                        }
                    }
                }
            }
            else
            {
                const int code = (nb[ni >> 1] >> ((ni & 1) * 4)) & 15;
                ++ni;
                if (code < 15)
                    v = (pq + code - 7) / HQ;
                else
                {
                    const int8_t q = (int8_t)*eb++;
                    if (q != -128)
                        v = (pq + q) / HQ;
                    else
                    {
                        int16_t a16;
                        memcpy(&a16, eb, 2);
                        eb += 2;
                        if (a16 != -32768)
                            v = d.hbase + a16 / HQ;
                        else
                        {
                            memcpy(&v, eb, 4);
                            eb += 4;
                        }
                    }
                }
            }
            d.t[k] = v;
            prev = v;
            havePrev = true;
        }
    }
    if (WRITE)
    {
        const uint16_t nbytes = (uint16_t)((nib.size() + 1) / 2);
        out->push_back((uint8_t)nbytes);
        out->push_back((uint8_t)(nbytes >> 8));
        for (size_t i = 0; i < nib.size(); i += 2)
            out->push_back((uint8_t)(nib[i] | (i + 1 < nib.size() ? nib[i + 1] << 4 : 0)));
        out->insert(out->end(), esc.begin(), esc.end());
    }
    d.heightsDone.store(true, std::memory_order_release);
}

inline void decodeHeights(DecBlock& d) { codeHeights<false>(d, nullptr, nullptr); }

// Decodes a general block's structure into d; the heights wait for decodeHeights.
inline void decodeGeneral(const uint8_t* payload, float hbase, DecBlock& d)
{
    d.sheet = false;
    d.heightsDone = false;
    d.hbase = hbase;
    const uint8_t P = payload[0], flags = payload[1], nEsc = payload[2], bPc = payload[3];
    const uint8_t* p = payload + 4;
    const uint8_t* pal = p;
    p += P;
    const int cbits = 2 << ((flags >> 2) & 3), cmax = (1 << cbits) - 1;
    const uint8_t* counts = p;
    p += BLOCK * BLOCK * cbits / 8;
    const uint8_t* esc = p;
    p += nEsc;
    uint16_t bitBytes;
    memcpy(&bitBytes, p, 2);
    p += 2;
    BitReader br(p);
    d.hsrc = p + bitBytes;
    int ei = 0, n = 0;
    for (int c = 0; c < BLOCK * BLOCK; ++c)
    {
        d.cellStart[c] = (uint16_t)n;
        const int bit = c * cbits;
        const int code = (counts[bit >> 3] >> (bit & 7)) & cmax;
        n += code < cmax ? code : esc[ei++];
    }
    d.cellStart[BLOCK * BLOCK] = (uint16_t)n;
    d.t.resize(n);
    d.area.resize(n);
    d.pidx.resize(n);
    d.west.resize(n);
    d.south.resize(n);
    d.derived.resize(n);
    const int bP = kBitsFor[P];
    const bool mixed = (flags & GF_ANY_DERIVED) && (flags & GF_ANY_EXPLICIT);
    const uint8_t allDerived = (flags & GF_ANY_DERIVED) ? 1 : 0;
    for (int c = 0; c < BLOCK * BLOCK; ++c)
    {
        const int ci = c & (BLOCK - 1), cj = c >> 4;
        const int nc = d.cellStart[c + 1] - d.cellStart[c];
        const int nW = ci > 0 ? d.cellStart[c] - d.cellStart[c - 1] : -1;
        const int nS = cj > 0 ? d.cellStart[c - BLOCK + 1] - d.cellStart[c - BLOCK] : -1;
        for (int k = d.cellStart[c]; k < d.cellStart[c + 1]; ++k)
        {
            d.area[k] = pal[br.get(bP)];
            d.pidx[k] = nc > 1 ? (uint16_t)br.get(bPc) : 0xffff;
            d.derived[k] = mixed ? (uint8_t)br.get(1) : allDerived;
            for (int s = 0; s < 2; ++s)
            {
                const int nn = s == 0 ? nW : nS;
                uint8_t v;
                if (nn >= 0)
                {
                    const uint32_t x = br.get(kBitsFor[nn + 1]);
                    v = x ? (uint8_t)(x - 1) : 0xff;
                }
                else
                {
                    const uint32_t code = br.get(2);
                    v = code == 0 ? 0xff : code < 3 ? (uint8_t)(code - 1) : (uint8_t)br.get(8);
                }
                (s == 0 ? d.west : d.south)[k] = v;
            }
        }
    }
}

inline void decodeSheet(const uint8_t* payload, float hbase, DecBlock& d)
{
    d.sheet = true;
    d.heightsDone = false;
    d.hbase = hbase;
    const SheetBody b = parseSheet(payload);
    for (int c = 0; c <= BLOCK * BLOCK; ++c)
        d.cellStart[c] = (uint16_t)c;
    const int n = BLOCK * BLOCK;
    d.t.resize(n);
    d.area.resize(n);
    d.pidx.assign(n, 0xffff);
    d.west.assign(n, 0);
    d.south.assign(n, 0);
    d.derived.resize(n);
    const int bP = kBitsFor[b.P];
    BitReader br(b.areaBits);
    const uint8_t allDerived = (b.flags & GF_ANY_DERIVED) ? 1 : 0;
    for (int c = 0; c < n; ++c)
    {
        d.area[c] = b.pal[br.get(bP)];
        d.derived[c] = b.derivedBits ? (b.derivedBits[c >> 3] >> (c & 7) & 1) : allDerived;
    }
    d.hsrc = b.heights;
}
}
