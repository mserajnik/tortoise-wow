// The navigation grid's encoder (NavGridEncoder.cpp): the grid stage of a map's tiles (or a transport model's) to the
// tile files NAME_AA_BB.ngt and the map index NAME.ngm, with the verify (a tile with an error is not written) and the
// reports NAME-stats.txt and NAME-borders.tsv (every link across a tile edge the two tiles' grids disagree on).
#pragma once
#include <string>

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
};

struct NavGridEncodeResult
{
    long tiles = 0, written = 0, failed = 0, verifyErrors = 0, borderIssues = 0, offMeshLines = 0;
    long bytes = 0;
};

bool NavGridEncodeMap(const NavGridEncodeParams& p, NavGridEncodeResult& r);
void NavGridOffMeshReport(const NavGridEncodeParams& p);
