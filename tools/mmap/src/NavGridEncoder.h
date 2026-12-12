// The navigation grid's encoder (NavGridEncoder.cpp): the grid stage of a map's tiles (or a transport model's) to the
// tile files NAME_AA_BB.ngt and the map index NAME.ngm, with the verify (a tile with an error is not written) and the
// reports NAME-stats.txt and NAME-borders.tsv (every link across a tile edge the two tiles' grids disagree on).
#pragma once
#include <array>
#include <string>
#include <vector>

struct NavGridEncodeParams
{
    std::string name;         // the files' prefix: "MMM" for a map, "goDDDDD" for a transport model
    int map = 0;              // the map id (a model's display id)
    std::string stageDir;     // the grid stage files (*.ngs) and the encoder's temporary files
    std::string outDir;       // the tile files and the index
    std::string reportDir;
    std::string mapsDir;      // the server's .map files (terrain heights)
    std::string offMeshPath;  // offmesh.txt (empty: none)
    int threads = 8;
    int quant = 8;            // the steep quantization (0: exact steepness)
    bool verify = true;
    bool model = false;       // a transport model's grid
    // Recast's minimum region area for the grid: an island (levels the links join, with no link to any other level,
    // counted across tile edges) of fewer levels than this leaves the grid, unless a creature spawn stands on it or an
    // off-mesh line ends on it (0: keep every island)
    int minIsland = 0;
    const std::vector<std::array<float, 3>>* spawns = nullptr;  // the map's creature spawns, world x, y, z
};

struct NavGridEncodeResult
{
    long tiles = 0, written = 0, failed = 0, verifyErrors = 0, borderIssues = 0, offMeshLines = 0;
    long bytes = 0;
};

bool NavGridEncodeMap(const NavGridEncodeParams& p, NavGridEncodeResult& r);
void NavGridOffMeshReport(const NavGridEncodeParams& p);
