#include "model.h"
#include "dbcfile.h"
#include "adtfile.h"
#include "vmapexport.h"

#include <algorithm>
#include <stdio.h>

// Turns a .mdx or .mdl path into the .m2 path that the archives hold.
static void ToM2Path(std::string& path)
{
    char const* ext = GetExtension(GetPlainName(path.c_str()));
    if (ext && (!strcmp(ext, ".mdx") || !strcmp(ext, ".mdl")))
        path.replace(path.length() - 4, 4, ".m2");
}

static bool MPQFileExists(std::string const& path)
{
    MPQFile f(path.c_str());
    return !f.isEof();
}

bool ExtractSingleModel(std::string& origPath, std::string& fixedName, StringSet& failedPaths)
{
    ToM2Path(origPath);

    std::string fixedPath = origPath;
    char* name = GetPlainName(&fixedPath[0]);
    fixname2(name, strlen(name));
    fixedName = AddCollisionSuffix(name, origPath);

    std::string output(szWorkDirWmo);                       // Stores output filename (possible changed)
    output += "/";
    output += fixedName;

    if (FileExists(output.c_str()))
        return true;

    // The archives keep the spaces of a name such as "RazorFen Leanto03.m2";
    // the spelling with underscores is the fallback.
    Model mdl(origPath);
    if (mdl.open(failedPaths))
        return mdl.ConvertToVMAPModel(output.c_str());
    if (fixedPath == origPath)
        return false;

    Model fixedMdl(fixedPath);
    if (!fixedMdl.open(failedPaths))
        return false;
    failedPaths.erase(origPath);
    return fixedMdl.ConvertToVMAPModel(output.c_str());
}

void ExtractGameobjectModels()
{
    printf("\n");
    printf("Extracting GameObject models...\n");
    DBCFile dbc("DBFilesClient\\GameObjectDisplayInfo.dbc");
    if (!dbc.open())
    {
        printf("Fatal error: Invalid GameObjectDisplayInfo.dbc file format!\n");
        exit(1);
    }

    std::string basepath = szWorkDirWmo;
    basepath += "/";
    std::string path;
    StringSet failedPaths;

    FILE* model_list = fopen((basepath + "temp_gameobject_models").c_str(), "wb");

    for (DBCFile::Iterator it = dbc.begin(); it != dbc.end(); ++it)
    {
        path = it->getString(1);

        if (path.length() < 4)
            continue;

        fixnamen((char*)path.c_str(), path.size());
        char* name = GetPlainName((char*)path.c_str());

        char const* ch_ext = GetExtension(name);
        if (!ch_ext)
            continue;

        //strToLower(ch_ext);

        // A display whose own file is missing gets no model, so it cannot take
        // the collision of another model with the same file name.
        std::string ownPath = path;
        ToM2Path(ownPath);
        if (!MPQFileExists(ownPath))
            continue;

        bool result = false;
        std::string listName = name;                        // name written to temp_gameobject_models
        if (!strcmp(ch_ext, ".wmo"))
        {
            result = ExtractSingleWmo(path);
            fixname2(name, strlen(name));
            listName = AddCollisionSuffix(name, path);
        }
        else
        {
            std::string fixedName;
            result = ExtractSingleModel(path, fixedName, failedPaths);
            listName = fixedName;
        }

        if (result)
        {
            uint32 displayId = it->getUInt(0);
            uint32 path_length = listName.size();
            fwrite(&displayId, sizeof(uint32), 1, model_list);
            fwrite(&path_length, sizeof(uint32), 1, model_list);
            fwrite(listName.c_str(), sizeof(char), path_length, model_list);
        }
    }

    fclose(model_list);

    if (!failedPaths.empty())
    {
        printf("Warning: Some models could not be extracted, see below\n");
        for (StringSet::const_iterator itr = failedPaths.begin(); itr != failedPaths.end(); ++itr)
            printf("Could not find file of model %s\n", itr->c_str());
        printf("A few of these warnings are expected to happen, so be not alarmed!\n");
    }

    printf("Done!\n");
}
