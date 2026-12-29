#include "project/ProjectManager.h"
#include "renderer/RenderSettings.h"
#include "scene/World.h"
#include "scripting/LuaEngine.h"
#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs=std::filesystem;
using namespace Flux;

static void check(bool passed,const std::string& message){
    if(!passed)throw std::runtime_error(message);
}

int main()try{
    auto root=fs::current_path()/("project-test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    check(fs::create_directory(root),"Cannot create project test directory");
    struct Cleanup{
        fs::path root;
        ~Cleanup(){std::error_code ec;fs::remove_all(root,ec);}
    } cleanup{root};
    ProjectManager project;
    check(project.createProject("Sample",root.u8string()),"Create project");
    auto source=root/"source";
    auto file=[&](const std::string& name,const std::string& text){
        check(ProjectManager::saveText((source/name).u8string(),text),"Write "+name);
    };
    file("plate.obj","mtllib plate.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl Plate\nf 1 2 3\n");
    file("plate.mtl","newmtl Plate\nKd 1 1 1\nmap_Kd maps/color.ppm\n");
    file("maps/color.ppm","P6\n1 1\n255\nRGB");
    file("notes.txt","Not referenced by this model");
    std::string path,error;
    auto import=[&](){
        return project.importAsset((source/"plate.obj").u8string(),ProjectManager::AssetKind::Model,path,error);
    };
    check(import(),"Import model and its material");
    auto models=fs::u8path(project.getModelsDir());
    check(fs::is_regular_file(models/"plate.mtl") && fs::is_regular_file(models/"maps/color.ppm"),"Copy sidecars");
    check(!fs::exists(models/"notes.txt"),"Ignore unrelated files");
    check(import(),"Identical imports are reusable");
    file("maps/color.ppm","P6\n1 1\n255\nBGR");
    check(!import() && !error.empty(),"Reject conflicts without overwriting existing assets");

    World world;
    check(world.initialize(),"Initialize physics");
    world.clearAllObjects();
    auto* plate=world.createObject("Plate",ObjectShape::CustomModel);
    plate->mesh.modelPath=path;
    int original=plate->id;
    int clone=world.createObject("Plate",ObjectShape::Empty)->id;
    auto* script=world.createObject("Controller",ObjectShape::Empty);
    script->script.enabled=true;
    script->script.scriptPath="Test.lua";
    check(project.createNewScript("Test.lua",
        "function onStart(self)\n"
        "  local all=scene.findAll('Plate')\n"
        "  all[2]:setRotation(-45,0,0)\n"
        "end\n"
        "function onReload() scene.setPosition('Plate',0,2,0) end\n"),"Write Lua");
    RenderSettings settings;
    settings.environmentFile="Library/Parts.fluxmesh";
    settings.editableEnvironment=true;
    settings.bakedLighting=false;
    check(project.saveScene("Level.fluxscene",world,settings),"Save scene");
    BuildSettings build;
    build.startupScene="Level.fluxscene";
    build.gameTitle="Project test";
    build.author="Sample Author";
    build.makeZip=false;
    check(project.saveBuildSettings(build),"Save build settings");
    auto restored=project.loadBuildSettings();
    check(restored.gameTitle==build.gameTitle && restored.author==build.author &&
          !restored.makeZip && restored.startupScene==build.startupScene,"Load build settings");
    fs::rename(root/"Sample",root/"Moved");
    check(project.openProject((root/"Moved").u8string()),"Reopen project after move");
    settings.bakedLighting=true;
    check(project.loadScene("Level.fluxscene",world,settings) && !settings.bakedLighting,"Restore lighting settings");
    auto model=fs::u8path(world.findById(original)->mesh.modelPath);
    check(fs::equivalent(model,root/"Moved/Assets/Models/plate.obj"),"Relocate imported model");
    LuaEngine lua;
    check(lua.initialize(&world,nullptr),"Initialize Lua");
    lua.updateObjectScripts(world,project.getScriptsDir(),.016f);
    check(world.findById(clone)->rotation.x==-45 && world.findById(original)->rotation.x==0,"Address duplicate names by id");
    lua.reloadScript(project.getScriptsDir()+"/Test.lua");
    check(world.findById(original)->position.y==2,"Discard previous script state on reload");
    return 0;
}catch(const std::exception& e){
    std::cerr<<e.what()<<'\n';
    return 1;
}
