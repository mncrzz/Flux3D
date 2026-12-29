#include "core/Engine.h"
#include "core/EditorHost.h"
#ifndef FLUX_PLAYER
#include "editor/EditorUI.h"
#endif
#include <iostream>
#include <filesystem>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace fs=std::filesystem;
int runFlux(int argc,char** argv) try {
    const auto invocation=fs::current_path();
    const auto host=fs::absolute(fs::u8path(argv[0])).parent_path();
#ifdef FLUX_PLAYER
    fs::current_path(host);
#else
    // Keep project and output paths relative to the caller. Only built-in
    // shaders, sounds and fonts are looked up beside the engine resources.
    for(auto folder:{host.parent_path(),invocation/"Engine",invocation,host}){
        if(fs::is_regular_file(folder/"shaders"/"space_surface.frag")){
            fs::current_path(folder);
            break;
        }
    }
    fs::create_directories("Settings");
#endif
    auto fromUser=[&](const std::string& p){
        auto value=(invocation/fs::u8path(p)).lexically_normal();
        auto rel=value.lexically_relative(fs::current_path());
        return (rel.empty()?value:rel).generic_u8string();
    };
#ifndef FLUX_PLAYER
    // Headless publishing uses the same packager as the Build dialog. It
    // reads only saved assets and never writes to the source scene.
    if(argc>=3 && std::string(argv[1])=="--new-project"){
        std::string preset=argc>3?argv[3]:"empty";
        if(preset!="empty" && preset!="studio" && preset!="orbit" && preset!="game")
            throw std::runtime_error("Choose empty, studio, orbit or game");
        bool ok=Flux::EditorUI::createTemplate(argv[2],preset=="studio"?1:preset=="orbit"?2:preset=="game"?3:0);
        std::cout<<(ok?"Created ":"Project exists or cannot be created ")<<argv[2]<<std::endl;
        return ok?0:1;
    }
    if(argc>=3 && std::string(argv[1])=="--build-project"){
        Flux::ProjectManager project;
        if(!project.openProject(fromUser(argv[2])))throw std::runtime_error("Cannot open project");
        Flux::BuildSettings cfg;
        cfg.makeZip=argc>3 && std::string(argv[argc-1])=="--zip";
        const int paths=argc-int(cfg.makeZip);
        if(paths>5)throw std::runtime_error("Usage: --build-project folder [title] [scene] [--zip]");
        cfg.gameTitle=paths>=4?argv[3]:project.getProject().name;
        cfg.startupScene=paths>=5?argv[4]:project.getProject().activeScene;
        std::string exe,log;
        bool ok=project.publish(cfg,exe,log);
        std::cout<<log<<std::endl;
        return ok?0:1;
    }
#endif
    Flux::LaunchOptions args;
    args.parse(argc, argv);
    if(!args.project.empty())args.project=fromUser(args.project);
    if(!args.capture.empty())args.capture=fromUser(args.capture);
#ifdef FLUX_PLAYER
    Flux::Engine engine(nullptr);
#else
    Flux::Engine engine(std::make_unique<Flux::EditorUI>());
#endif
    if (!engine.initialize(1280, 720, args)) {
        return -1;
    }
    engine.run();
    engine.shutdown();
    return engine.failed() ? 1 : 0;
} catch (const std::exception& e) {
    std::cerr << "Flux3D: " << e.what() << std::endl;
    return 1;
}

#ifdef _WIN32
int wmain(int argc,wchar_t** argv){
    std::vector<std::string> utf8;
    std::vector<char*> args;
    for(int i=0;i<argc;++i)utf8.emplace_back(fs::path(argv[i]).u8string());
    for(auto& text:utf8)args.push_back(text.data());
    args.push_back(nullptr);
    return runFlux(argc,args.data());
}
#else
int main(int argc,char** argv){return runFlux(argc,argv);}
#endif
