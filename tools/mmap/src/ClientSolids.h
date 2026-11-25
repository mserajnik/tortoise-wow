#ifndef MMAP_CLIENT_SOLIDS_H
#define MMAP_CLIENT_SOLIDS_H

// The solid-model rule of the client-rule grid.
//
// The client lets a body walk out of a model through faces wound away from it, and never in:
// it meets a face only from the front, and it has no push-out. So the grid has levels inside
// solid models and inside thick floor slabs, where a body can stand but never gets to. The grid
// keeps the moves that succeed one way only out of its links, so such levels form areas of
// their own, which the play area never enters.
//
// The rule classifies every area of a map: "reached" when a walk from the play area gets
// there, with the one-way moves as directed edges between areas; "leave-only" when it is not
// reached but leads to the play area; "isolated" when neither. The play area is every area of
// at least seedArea that does not lie under the back of a model face. A not reached area whose
// sampled levels all lie under the back of a model face (the first model face straight above
// is met from behind) leaves the grid, unless a creature spawns in it: then it keeps its
// levels and gets one-way exits along its one-way moves, so the creature can walk out.
//
// Every tile's grid reaches 4 or 5 cells into its neighbours, so the areas of a map are joined
// across the tile seams by the levels that two tiles' grids share. That needs every tile's
// grid twice: a survey pass over all tiles of a map, the join, and then the build.

#include "ClientNav.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace MMAP
{
    // The class of an area.
    enum CnSolidBits : uint8_t
    {
        CS_LEAVEONLY = 1,  // not reached; it leads to the play area
        CS_ISOLATED = 2,   // not reached; it does not lead to the play area
        CS_UNDER = 4,      // every sampled level lies under the back of a model face
        CS_DROP = 8,       // leaves the grid (not reached, under, no spawn)
        CS_SPAWN = 16,     // a creature spawns in it
    };

    // One tile's grid, summed up for the map-wide join.
    struct CnSurvey
    {
        uint32_t tileX = 0, tileY = 0;
        uint32_t nLevels = 0;
        int nAreas = 0;
        // per area
        std::vector<uint32_t> interior;  // levels in the tile's own cells
        std::vector<uint8_t> ups;        // sampled levels under the back of a model face
        std::vector<uint8_t> tested;     // sampled levels
        std::vector<uint32_t> spawns;    // creature spawns
        std::vector<std::array<float, 3>> point;  // world x, y, z of its first level in the tile's own cells
        std::vector<int> model;          // index into models of a face over it, or -1
        std::vector<std::string> models;
        std::vector<std::pair<int, int>> edges;  // one-way moves between two areas, from first to second
        struct Ring { int32_t gi, gj; float t; int area; };
        std::vector<Ring> ring;          // the levels of the cells that the neighbour tiles' grids share
        struct Spawn { int area; float x, y, z; };
        std::vector<Spawn> spawnAt;
    };

    // The decision for one tile: the class of every area of its grid (0: reached).
    struct CnTileSolids
    {
        uint32_t nLevels = 0;
        int nAreas = 0;
        std::vector<uint8_t> cls;
    };

    typedef std::map<uint32_t, CnTileSolids> CnMapSolids;  // by tileX << 16 | tileY

    inline uint32_t cnTileKey(uint32_t tileX, uint32_t tileY) { return tileX << 16 | tileY; }

    struct CnSurveyParams
    {
        int border = 0;           // cells of the grid outside the tile on each side
        int samples = 5;          // sampled levels per area and tile
        uint32_t maxSampled = 200000;  // larger areas are not sampled (so they never count as under)
        float rayLen = 40.0f;     // length of the upward ray
    };

    // Sums up one tile's grid. spawns: world x, y, z of the creature spawns of the map; modelOf: the
    // model's name for a triangle of world.tris.
    void cnSurvey(const CnWorld& world, const CnGrid& grid, const CnSurveyParams& p,
                  const std::vector<std::array<float, 3>>& spawns, std::string (*modelOf)(const void*, int), const void* modelCtx,
                  CnSurvey& out);

    // Matches a spawn to a level: the level of its cell nearest in height within 2 yd, or -1.
    int cnSpawnLevel(const CnGrid& grid, float wx, float wy, float wz);

    // Joins the surveys of one map's tiles and classifies its areas; writes the decisions and the
    // log to f (may be null). seedArea and cellArea in yd2.
    void cnJoinSolids(uint32_t mapId, std::vector<CnSurvey>& surveys, float cellArea, float seedArea, FILE* f, CnMapSolids& out);
}

#endif
