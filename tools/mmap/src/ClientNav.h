#ifndef MMAP_CLIENT_NAV_H
#define MMAP_CLIENT_NAV_H

// The client's movement rules for the navigation grid of MoveMapGen.
//
// The 1.12 client moves a body that is a square box of half-width r and height
// H over an inverted square pyramid whose apex is the feet (the bevel rises
// 1.849399 yd per yard out). It sweeps that body against every collision face
// it approaches from the front (one-sided faces), steps up any riser within its
// step height whatever the riser's slope, and stands on a face whose slope is
// within its floor limit. This file decides the navigation grid's levels and
// their links by those rules, measured directly against the collision
// triangles, in place of Recast's voxel filters (slope marking, low-hanging
// obstacles, ledges, headroom, erosion and the median filter).
//
// For a point (x, z) and a triangle, the feet heights at which the body would
// overlap the triangle form one interval [lo, hi]: hi is where the body comes to
// rest on the triangle when dropped from above (the pyramid touches it), lo where
// the box top would touch it from below. A level is the top of such an interval
// of an up-facing support triangle where the body is free; the connections
// between levels of neighbouring cells are tested with the client's moves: lift,
// horizontal sweep, settle.

#include <cstdint>
#include <vector>

namespace MMAP
{
    enum CnTriFlags : uint8_t
    {
        CN_TERRAIN = 1,  // a terrain triangle (else a model triangle)
        CN_SUPPORT = 2,  // a body may stand on it
    };

    // Support classes, in order of preference.
    enum CnClass : uint8_t
    {
        CN_NONE = 0,
        CN_STEEP = 1,  // NAV_STEEP_SLOPES
        CN_GROUND = 2,
    };

    struct CnConfig
    {
        float radius = 0.2f;              // body half-width r
        float height = 1.5f;              // body height H
        float cone = 1.849399f;           // rise of the foot pyramid per yard out
        float contact = 1.0f / 36.0f;     // overlap the client ignores (contact distance)
        float stepTransition = 1.2f;      // riser between terrain and model
        float stepOther = 1.8f;           // any other riser
        float cosGround = 0.6156615f;     // cos 52
        float cosSteepTerrain = 0.2588190f; // cos 75
        float cosSteepModel = 0.4848096f; // cos 61
        float lift = 0.05f;               // lift above the higher level for the horizontal sweep
        float supportTol = 0.05f;         // contacts within this of a level carry it
        float flatFace = 0.5f;            // |normal y| from which a face through the body blocks from both sides
        float stepLift = 0.0f;            // when > 0, the client's step after a refused sweep (see move)
    };

    struct CnTri
    {
        float v[9];      // three vertices (Recast coordinates: x, y up, z)
        float n[3];      // unit normal of the client's front
        float bmin[3];
        float bmax[3];
        uint8_t flags;
        uint8_t cls;     // CnClass when it carries a body
        int src;         // index of the triangle in the input
    };

    struct CnHit
    {
        int tri;
        float lo, hi, s; // feet-height interval of overlap; s: height of the contact point at hi
        bool edge;       // the contact point lies on an edge of the triangle (a ridge or a riser top)
    };

    struct CnLevel
    {
        float t;         // feet height
        float s;         // riser measure: the height of the contact when it is an edge, else the feet height
        uint8_t cls;     // CnClass
        uint8_t terrain; // the carrying contact is terrain
        uint8_t con[4];  // partner level index in the neighbour cell (Recast direction), 0xff none
    };

    struct CnStats
    {
        long cells = 0, hitTests = 0, levels = 0, links = 0, oneWay = 0, fastLinks = 0, sweeps = 0;
        long swimTried = 0, swimLinks = 0, swimExits = 0, swimGaps = 0;
        double secLevels = 0, secLinks = 0, secSwim = 0;
    };

    // ngswim: a swim link of the grid, level k of a cell to level kb of its neighbour in Recast direction dir (the
    // stage's record, NavGrid::DSwim)
    struct CnSwim
    {
        int32_t cell;
        uint8_t k, dir, kb, gap;  // gap: the cells crossed, 1 for the neighbour cell
    };

    // ngswim: the longest swim crossing, in cells (4 yd): from a level in deep water straight across cells without a
    // level the swimmer could stop on (a steep bank, a post, a rock) to a level up to this many cells away
    static const int SWIM_GAP = 15;

    // ngswim: a cell crossed between the two ends of a swim move: its centre and its hits
    struct CnMid
    {
        float x, z;
        const std::vector<CnHit>* hits;
    };

    class CnWorld
    {
    public:
        CnConfig cfg;
        std::vector<CnTri> tris;

        // Builds the triangle list and its 2D bucket grid over [minx, maxx] x [minz, maxz].
        void build(const float* verts, const int* triIdx, int ntris, const uint8_t* flags, const uint8_t* cls,
                   float minx, float minz, float maxx, float maxz);

        // Triangles whose bounds overlap the rectangle (each once).
        void query(float minx, float minz, float maxx, float maxz, std::vector<int>& out) const;

        // Overlap interval of the body over the axis-aligned centre segment (ax, az) to
        // (bx, bz) (a point when equal) with half-width r. False when the triangle misses
        // the footprint.
        bool footprint(const CnTri& t, float ax, float az, float bx, float bz, float r,
                       float& lo, float& hi, float& s, bool* edge = nullptr) const;

        // Height of the triangle's plane at (x, z) when the point lies in its projection.
        bool heightAt(const CnTri& t, float x, float z, float& y) const;

        // Overlap intervals of every triangle under the point's footprint.
        void hitsAt(float x, float z, std::vector<CnHit>& out) const;

        // The nearest triangle along a ray from o in the unit direction d within maxLen, seen from either
        // side, or -1; t is its distance. skipTerrain leaves out the terrain triangles.
        int rayFirst(const float* o, const float* d, float maxLen, float& t, bool skipTerrain) const;

        // The first model face straight above the point (within maxLen) is met from behind: the point lies
        // under the back of a model face, as inside a solid model or a floor slab. tri: that face.
        bool underBack(float x, float y, float z, float maxLen, int& tri) const;

        // Levels at a point from its hits, highest first.
        void levelsAt(float x, float z, const std::vector<CnHit>& hits, std::vector<CnLevel>& out) const;

        // One move of the body from level a at c to level b at n (lift, horizontal sweep, settle). With
        // cfg.stepLift a move the plain sweep refuses is tried again as the client steps: lift from a by up to
        // the step (the pair's riser limit, at most cfg.stepLift) or to the first face above, sweep there, settle on b.
        bool move(float cx, float cz, const std::vector<CnHit>& hc, const CnLevel& a,
                  float nx, float nz, const std::vector<CnHit>& hn, const CnLevel& b) const;

        // ngswim: a swimmer's move from level a at c to level b at n with its feet at height z: the rise from a to z
        // (stopped by a face that looks down, or by a flat face from either side), the horizontal sweep at z (as
        // move's), the body free at z over n, and the sink from z onto b (stopped by a face that looks up, or by a flat
        // face from either side).
        // mid: the cells crossed between c and n (a crossing of more than one cell), in order from c, whose faces the
        // sweep meets too and over which the body must be free at z.
        // columns: false when the caller has checked the rise and the sink itself (freeAt over each column).
        bool swimMove(float cx, float cz, const std::vector<CnHit>& hc, const CnLevel& a,
                      float nx, float nz, const std::vector<CnHit>& hn, const CnLevel& b, float z,
                      const std::vector<CnMid>* mid = nullptr, bool columns = true) const;

        // ngswim: the body is free with its feet at y over (x, z) among the hits there (the level rule of levelsAt: a
        // wall blocks a body whose centre lies in front of it, a floor or ceiling from either side).
        bool freeAt(float x, float z, const std::vector<CnHit>& hits, float y) const;

        // Riser limit between two levels.
        float stepLimit(const CnLevel& a, const CnLevel& b) const
        {
            return a.terrain != b.terrain ? cfg.stepTransition : cfg.stepOther;
        }

        bool allTerrain(const std::vector<CnHit>& h) const
        {
            for (const CnHit& x : h)
                if (!(tris[x.tri].flags & CN_TERRAIN))
                    return false;
            return true;
        }

    private:
        float m_gminx = 0, m_gminz = 0, m_bucket = 2.0f;
        int m_gw = 0, m_gh = 0;
        std::vector<int> m_start;
        std::vector<int> m_items;
        mutable std::vector<uint32_t> m_stamp;
        mutable uint32_t m_stampId = 0;
    };

    // Levels and links of a square grid of cells (a whole map tile with its border).
    class CnGrid
    {
    public:
        int w = 0;            // cells per side
        float ox = 0, oz = 0; // world position of cell (0, 0)'s lower corner
        float cs = 0;
        // The navigation grid (ng1): a cell's centre from its index on the world's lattice of cells, so that every tile
        // whose grid holds a cell (its own cells or its border ring) puts it at the same float position; from the
        // tile's own origin (ox + (i + 0.5) * cs) two tiles differed in the last bits, and a level on a knife edge
        // could exist in one tile's grid and not the other's.
        long long ix0 = 0, iz0 = 0;
        double csd = 0;
        float cx(int i) const { return csd > 0 ? (float)((ix0 + i + 0.5) * csd) : ox + (i + 0.5f) * cs; }
        float cz(int j) const { return csd > 0 ? (float)((iz0 + j + 0.5) * csd) : oz + (j + 0.5f) * cs; }
        std::vector<uint32_t> start;  // per cell, index of its first level; size w*w+1
        std::vector<CnLevel> levels;  // per cell ascending by t

        // The level pairs of neighbouring cells whose move succeeds one way only: from a to b when f, from b
        // to a when g. The links hold only the pairs that succeed both ways.
        struct OneWay { uint32_t a, b; uint8_t f, g; };
        std::vector<OneWay> oneway;

        void build(const CnWorld& world, int cells, float originX, float originZ, float cellSize, CnStats& st);

        // ngswim: the swim links. lstart (w*w + 1) and ltop give each cell's water surfaces (liquid of the water class),
        // ascending. A level is in deep water when the lowest water surface above it lies more than swimDepth above it
        // (the server's TerrainInfo::IsSwimmable: 1.5 yd). From a level in deep water, in each direction, a level of the
        // neighbour cell that the walk links do not join is swim-linked when the swimmer's move (CnWorld::swimMove)
        // succeeds both ways at some feet height from the higher level plus cfg.lift up to the water surface (both
        // surfaces when both are deep), or up to the surface plus the step limit onto a level not in deep water
        // (stepping out onto a shore, a dock or a shallow floor; the water surface counts as terrain). Where the level
        // has neither a walk link nor a swim link in that direction, the same test runs across 2 to SWIM_GAP cells to
        // the first cell with a level it reaches (the cells between have no level the swimmer could stop on). Both
        // directions of each link go to out.
        void swimLinks(const CnWorld& world, const std::vector<uint32_t>& lstart, const std::vector<float>& ltop,
                       float swimDepth, std::vector<CnSwim>& out, CnStats& st) const;

        // The areas: the sets of levels that the links join. area[k] is the area of level k; the areas are
        // numbered 0 to count-1 in the order of their first level, so the same grid gives the same numbers.
        int areas(std::vector<int>& area) const;

        // The cell of every level.
        void cells(std::vector<uint32_t>& cellOf) const;

        // Removes the levels with drop[k] != 0, their links and the one-way pairs that touch them.
        void dropLevels(const std::vector<uint8_t>& drop);
    };
}

#endif
