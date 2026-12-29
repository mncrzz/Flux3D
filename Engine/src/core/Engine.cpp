#include "core/Engine.h"
#include "scene/World.h"
#include "renderer/RenderSystem.h"
#include "renderer/EnvironmentRenderer.h"
#include "scripting/LuaEngine.h"
#include "project/ProjectManager.h"
#include "core/EditorHost.h"
#include "ui/GameUISystem.h"
#include "camera.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#define GLFW_EXPOSE_NATIVE_WIN32
#endif

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#ifdef _WIN32
#include <GLFW/glfw3native.h>
#endif
#include "stb_image.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <thread>
#include <iostream>

namespace fs = std::filesystem;

namespace Flux {

namespace {

std::string toLowerAscii(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

void applyWindowIcon(GLFWwindow* win, const std::string& path) {
    if (!win || path.empty()) return;
    fs::path p = fs::u8path(path);
    if (!fs::exists(p)) return;

    std::string ext = toLowerAscii(p.extension().u8string());
#ifdef _WIN32
    if (ext == ".ico") {
        std::wstring wp = p.wstring();
        HWND hwnd = glfwGetWin32Window(win);
        if (hwnd) {
            HICON bigIcon = static_cast<HICON>(LoadImageW(nullptr, wp.c_str(), IMAGE_ICON,
                GetSystemMetrics(SM_CXICON), GetSystemMetrics(SM_CYICON), LR_LOADFROMFILE));
            HICON smallIcon = static_cast<HICON>(LoadImageW(nullptr, wp.c_str(), IMAGE_ICON,
                GetSystemMetrics(SM_CXSMICON), GetSystemMetrics(SM_CYSMICON), LR_LOADFROMFILE));
            if (!bigIcon) {
                bigIcon = static_cast<HICON>(LoadImageW(nullptr, wp.c_str(), IMAGE_ICON, 0, 0, LR_LOADFROMFILE | LR_DEFAULTSIZE));
            }
            if (bigIcon) SendMessageW(hwnd, WM_SETICON, ICON_BIG, reinterpret_cast<LPARAM>(bigIcon));
            if (smallIcon) SendMessageW(hwnd, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(smallIcon));
            else if (bigIcon) SendMessageW(hwnd, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(bigIcon));
        }
        return;
    }
#endif

    std::ifstream iconIn(p, std::ios::binary | std::ios::ate);
    if (!iconIn.is_open()) return;
    std::streamsize sz = iconIn.tellg();
    iconIn.seekg(0, std::ios::beg);
    std::vector<unsigned char> buf(static_cast<size_t>(sz));
    if (iconIn.read(reinterpret_cast<char*>(buf.data()), sz)) {
        int iw = 0, ih = 0, ich = 0;
        unsigned char* pixels = stbi_load_from_memory(buf.data(), static_cast<int>(sz), &iw, &ih, &ich, 4);
        if (pixels) {
            GLFWimage img{ iw, ih, pixels };
            glfwSetWindowIcon(win, 1, &img);
            stbi_image_free(pixels);
        }
    }
}

} // namespace

Engine::Engine(std::unique_ptr<EditorHost> tools) :editor(std::move(tools)) {}
Engine::~Engine() { shutdown(); }


bool Engine::initialize(int width, int height, const LaunchOptions& args) {
    options = args;
    if (options.headless() || options.sizeRequested) {
        width = options.width;
        height = options.height;
    }
#ifdef _WIN32
    {
        if (!options.headless()) {
            DWORD attached[2]{};
            if (GetConsoleProcessList(attached, 2)==1) FreeConsole();
        }
    }
#endif

    scrWidth = width;
    scrHeight = height;
    lastX = width * 0.5f;
    lastY = height * 0.5f;

    std::string windowTitle = "Flux3D Engine";
    std::string bootScene;
    std::string iconPath;
    std::string projectDir;
    bool bootFullscreen = false;

    // Check standalone build config
    if (!editor && fs::exists(fs::u8path("startup.fluxcfg"))) {
        std::ifstream cfg(fs::u8path("startup.fluxcfg"), std::ios::binary);
        std::string line;
        std::string ver;
        while (std::getline(cfg, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            std::string k = line.substr(0, eq);
            std::string v = line.substr(eq + 1);
            if (k == "standalone" && v == "1") standaloneMode = true;
            else if (k == "projectName") windowTitle = v;
            else if (k == "version") ver = v;
            else if (k == "scene") bootScene = v;
            else if (k == "root") projectDir = v;
            else if (k == "width") scrWidth = std::max(320, std::stoi(v));
            else if (k == "height") scrHeight = std::max(240, std::stoi(v));
            else if (k == "fullscreen") bootFullscreen = (v == "1");
            else if (k == "icon") iconPath = v;
        }
        if (standaloneMode && !ver.empty()) windowTitle += " v" + ver;
    }

    if(options.sizeRequested){scrWidth=options.width;scrHeight=options.height;}
    if(options.windowMode>=0)bootFullscreen=options.windowMode==1;
    if(!standaloneMode && !editor){
        std::cerr<<"FluxPlayer needs startup.fluxcfg next to the executable"<<std::endl;
        return false;
    }
    if (standaloneMode) {
        showUI = false;
        cameraMode = true;
        isPlaying = true;
        if (iconPath.empty()) {
            if (fs::exists(fs::u8path("icon.ico"))) iconPath = "icon.ico";
            else if (fs::exists(fs::u8path("icon.png"))) iconPath = "icon.png";
        }
    } else if (iconPath.empty() && fs::exists(fs::u8path("textures/icon.ico"))) {
        iconPath = "textures/icon.ico";
    }

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return false;
    }

    const bool hub=editor && (options.hub || (!options.headless() && options.project.empty() && options.scene.empty()));
    int centerX=0,centerY=0;
    if(hub && !options.headless() && !options.sizeRequested){
        int x=0,y=0,w=0,h=0;
        glfwGetMonitorWorkarea(glfwGetPrimaryMonitor(),&x,&y,&w,&h);
        scrWidth=std::min(1000,std::max(480,w-48));
        scrHeight=std::min(624,std::max(320,h-80));
        centerX=x+(w-scrWidth)/2;centerY=y+(h-scrHeight)/2;
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    if (options.headless()) {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
    }else if(!hub && !standaloneMode && !options.sizeRequested)glfwWindowHint(GLFW_MAXIMIZED,GLFW_TRUE);

    GLFWmonitor* monitor = (standaloneMode && bootFullscreen && !options.headless()) ? glfwGetPrimaryMonitor() : nullptr;
    if (monitor) {
        const auto* mode = glfwGetVideoMode(monitor);
        scrWidth = mode->width;
        scrHeight = mode->height;
    }
    // The hidden native window owns the GL context only. Windows can constrain
    // its drawable to the work area, even for an invisible 4K window.
    bool smallWindow = options.headless() && standaloneMode;
    window = glfwCreateWindow(smallWindow ? 64 : scrWidth, smallWindow ? 64 : scrHeight,
                              windowTitle.c_str(), monitor, nullptr);
    if (!window) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return false;
    }

    applyWindowIcon(window, iconPath);
    if(hub && !options.headless()){
        glfwSetWindowSizeLimits(window,480,400,GLFW_DONT_CARE,GLFW_DONT_CARE);
        if(!options.sizeRequested)glfwSetWindowPos(window,centerX,centerY);
    }
    if(!options.headless())glfwGetFramebufferSize(window,&scrWidth,&scrHeight);

    glfwMakeContextCurrent(window);
    glfwSwapInterval(options.headless() ? 0 : 1);
    glfwSetWindowUserPointer(window, this);

    glfwSetFramebufferSizeCallback(window, [](GLFWwindow* win, int w, int h) {
        auto* eng = static_cast<Engine*>(glfwGetWindowUserPointer(win));
        if (eng && !eng->options.headless() && w > 0 && h > 0) {
            eng->scrWidth = w;
            eng->scrHeight = h;
        }
    });

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
        std::cerr << "Failed to initialize GLAD" << std::endl;
        return false;
    }

    if (options.headless()) {
        glGenFramebuffers(1, &captureFBO);
        glBindFramebuffer(GL_FRAMEBUFFER, captureFBO);
        glGenRenderbuffers(1, &captureColor);
        glBindRenderbuffer(GL_RENDERBUFFER, captureColor);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, scrWidth, scrHeight);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, captureColor);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            std::cerr << "Cannot allocate capture target at " << scrWidth << " x " << scrHeight << std::endl;
            return false;
        }
        glBindRenderbuffer(GL_RENDERBUFFER, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    } else {
        // Avoid a white flash while loading the scene.
        glClearColor(0.12f, 0.12f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        glfwSwapBuffers(window);
    }
    glfwPollEvents();

    glEnable(GL_DEPTH_TEST);

    camera = std::make_unique<Camera>(glm::vec3(0.0f, 3.5f, 14.0f));
    camera->MovementSpeed=6.5f;
    world = std::make_unique<World>();
    audio = std::make_unique<AudioEngine>();
    renderer = std::make_unique<RenderSystem>();
    lua = std::make_unique<LuaEngine>();
    project = std::make_unique<ProjectManager>();
    gameUI = std::make_unique<GameUISystem>();

    if (!world->initialize()) return false;
    if (!options.headless()) audio->initialize();
    world->setAudioEngine(audio.get());
    world->setModelAssetProvider([this](const std::string& p) { return renderer->getOrLoadModel(p); });
    if (!renderer->initialize(scrWidth, scrHeight)) return false;
    if (!gameUI->initialize()) return false;
    if (!lua->initialize(world.get(), camera.get(), window)) return false;
    lua->setTrace(options.headless());
    lua->setAudioEngine(audio.get());
    lua->setRenderSystem(renderer.get());
    lua->setGameUISystem(gameUI.get());

    glfwSetCursorPosCallback(window, [](GLFWwindow* win, double xpos, double ypos) {
        auto* eng = static_cast<Engine*>(glfwGetWindowUserPointer(win));
        if (!eng || !eng->camera || eng->options.headless()) return;
        bool hasChar = false;
        if (eng->isPlaying && eng->world) {
            for (const auto& o : eng->world->getObjects()) {
                if (o.character.enabled && eng->world->isGloballyActive(o.id)) { hasChar = true; break; }
            }
        }
        bool rmbFly = !eng->standaloneMode && !hasChar && eng->editor && eng->editor->isViewportHovered() &&
                      glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        if (!eng->cameraMode && !rmbFly) {
            eng->firstMouse = true;
            return;
        }
        if (eng->firstMouse) {
            eng->lastX = static_cast<float>(xpos);
            eng->lastY = static_cast<float>(ypos);
            eng->firstMouse = false;
        }
        float xoff = static_cast<float>(xpos) - eng->lastX;
        float yoff = eng->lastY - static_cast<float>(ypos);
        eng->lastX = static_cast<float>(xpos);
        eng->lastY = static_cast<float>(ypos);

        float sensMult = 1.0f;
        if (eng->isPlaying && eng->world) {
            for (const auto& o : eng->world->getObjects()) {
                if (o.active && o.camera.enabled && o.camera.isMainCamera) {
                    sensMult = std::max(0.01f, o.camera.mouseSensitivity / 0.1f);
                    break;
                }
            }
        }
        eng->camera->ProcessMouseMovement(xoff * sensMult, yoff * sensMult);
        if (eng->lua) eng->lua->setMouseDelta(xoff, yoff);
    });

    glfwSetScrollCallback(window, [](GLFWwindow* win, double, double yoff) {
        auto* eng = static_cast<Engine*>(glfwGetWindowUserPointer(win));
        if (!eng || !eng->camera) return;
        if (eng->isPlaying && eng->world && eng->world->getGrabbedObjectId() != 0) {
            eng->scrollDelta += static_cast<float>(yoff);
            return;
        }
        if (eng->cameraMode || (eng->editor && eng->editor->isViewportHovered())) {
            if (eng->renderer && !eng->renderer->getSettings().environmentFile.empty())
                eng->camera->Zoom = std::clamp(eng->camera->Zoom - 3.f * static_cast<float>(yoff), 34.f, 95.f);
            else eng->camera->ProcessMouseScroll(static_cast<float>(yoff));
        }
    });

    if (!options.headless()) glfwSetInputMode(window, GLFW_CURSOR, standaloneMode ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);

    if (standaloneMode) {
        if(!projectDir.empty()){
            if(!project->openProject(projectDir))return false;
        }else project->setRootDir(".");
        if (!bootScene.empty()) {
            if (!project->loadScene(bootScene, *world, renderer->getSettings())) return false;
        }
        bool bootHasChar = false;
        bool bootHasButtons = false;
        for (const auto& o : world->getObjects()) {
            if (o.character.enabled && world->isGloballyActive(o.id)) bootHasChar = true;
            if (o.active && o.ui.enabled && o.ui.visible && o.ui.type == UIElementType::Button) bootHasButtons = true;
        }
        cameraMode = bootHasChar || !bootHasButtons;
        if (!options.headless()) glfwSetInputMode(window, GLFW_CURSOR, cameraMode ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
    } else {
        if (!editor->initialize(window)) return false;
        if(options.headless())editor->previewPanel(options.panel,options.inspectObject);
        editor->setAudioEngine(audio.get());
        if(hub){
            if(!editor->chooseProject(window,options,capture,captureFBO,*project,*world,renderer->getSettings())){
                glfwSetWindowShouldClose(window,GLFW_TRUE);
                return true;
            }
            if(!options.headless()){
                glfwSetWindowSizeLimits(window,GLFW_DONT_CARE,GLFW_DONT_CARE,GLFW_DONT_CARE,GLFW_DONT_CARE);
                if(!options.sizeRequested)glfwMaximizeWindow(window);
                glfwGetFramebufferSize(window,&scrWidth,&scrHeight);
            }
        }else{
            std::string savedProj = options.project.empty()?editor->getSavedProjectDir():options.project;
            if(!options.project.empty() && !fs::exists(fs::u8path(savedProj+"/project.fluxproj"))){
                std::cerr<<"Project not found "<<savedProj<<std::endl;return false;
            }
            if (!savedProj.empty() && fs::exists(fs::u8path(savedProj + "/project.fluxproj"))) {
                if(!project->openProject(savedProj))return false;
            } else {
                if(!project->ensureDefaultProject())return false;
            }
            const auto initialScene=options.scene.empty()?project->getProject().activeScene:options.scene;
            std::string scenePath = project->getScenesDir() + "/" + initialScene;
            if (fs::exists(fs::u8path(scenePath))) {
                if(!project->loadScene(initialScene, *world, renderer->getSettings())){
                    std::cerr<<"Could not open scene "<<scenePath<<std::endl;
                    return false;
                }
            } else {
                if(!options.scene.empty() || !project->listAssets("Scenes").empty()){
                    std::cerr<<"Scene not found "<<scenePath<<std::endl;return false;
                }
                if(!project->saveScene("Main.fluxscene", *world, renderer->getSettings()))return false;
            }
        }
    }

    std::cout << "OpenGL: " << glGetString(GL_VERSION) << " / " << glGetString(GL_RENDERER) << std::endl;
    if (!renderer->prepareEnvironment({},options.textureLimit)) return false;
    renderer->syncEnvironment(*world);
    project->initialView(*camera,renderer->getSettings());
    if(options.customView){
        *camera=Camera(options.eye,{0,1,0},options.yaw,options.pitch);
        camera->Zoom=options.fov;
    }
    if (options.verify) verifyProject();
    if(standaloneMode)startView();
    std::cout << "Flux3D Engine initialized." << std::endl;
    return true;
}


void Engine::processInput(float dt) {
    static bool escWas = false;
    static bool tabWas = false;
    static bool f1Was = false;
    static bool f5Was = false;

    bool escDown = glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS;
    if (escDown && !escWas) {
        if (standaloneMode) {
            glfwSetWindowShouldClose(window, true);
        } else if (isPlaying) {
            restoreEditorSession();
        } else if (cameraMode) {
            cameraMode = false;
            glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
            firstMouse = true;
        }
    }
    escWas = escDown;

    if (lua) {
        int lockCmd = lua->consumePendingCursorLock();
        if (lockCmd != -1) {
            cameraMode = (lockCmd != 0);
            glfwSetInputMode(window, GLFW_CURSOR, cameraMode ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
            firstMouse = true;
        }
        lua->setCurrentCursorLocked(cameraMode);
    }

    bool wantText = (!standaloneMode && editor && editor->isWantTextInput());

    if (!standaloneMode) {
        bool tabDown = glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS;
        if (tabDown && !tabWas && !wantText) {
            cameraMode = !cameraMode;
            glfwSetInputMode(window, GLFW_CURSOR, cameraMode ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
            firstMouse = true;
        }
        tabWas = tabDown;

        bool f1Down = glfwGetKey(window, GLFW_KEY_F1) == GLFW_PRESS;
        if (f1Down && !f1Was) {
            showUI = !showUI;
        }
        f1Was = f1Down;

        bool f5Down = glfwGetKey(window, GLFW_KEY_F5) == GLFW_PRESS;
        if (f5Down && !f5Was) {
            std::string err;
            if (renderer->reloadAllShaders(&err)) {
                editor->setStatusMessage("Reloaded all shaders from disk.", false);
            } else {
                editor->setStatusMessage(err, true);
            }
        }
        f5Was = f5Down;
    }

    bool hasActiveChar = false;
    if (isPlaying) {
        for (auto& o : world->getObjectsMutable()) {
            if(o.character.enabled && world->isGloballyActive(o.id)){hasActiveChar=true;break;}
        }
    }

    bool rmbFly = !standaloneMode && !hasActiveChar && editor && editor->isViewportHovered() &&
                  glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    bool canFly = (cameraMode || rmbFly) && !wantText;

    if (hasActiveChar) {
        glm::vec3 wish(0.0f);
        bool jump = false;
        if (!pausedCursor && (standaloneMode || (!wantText && (!previewWalker || cameraMode)))) {
            glm::vec3 fwd = camera->Front;
            fwd.y = 0.0f;
            if (glm::length(fwd) > 0.001f) fwd = glm::normalize(fwd);
            glm::vec3 right = glm::normalize(glm::cross(fwd, glm::vec3(0, 1, 0)));
            auto held=[&](int k){return glfwGetKey(window,k)==GLFW_PRESS?1.f:0.f;};
            glm::vec3 input=editor?editor->movementInput():
                glm::vec3(held(GLFW_KEY_D)-held(GLFW_KEY_A),held(GLFW_KEY_SPACE),held(GLFW_KEY_W)-held(GLFW_KEY_S));
            wish=right*input.x+fwd*input.z;
            jump=input.y>0;
            if(auto* walker=world->findById(previewWalker))
                walker->character.moveSpeed=held(GLFW_KEY_LEFT_SHIFT)?5.6f:3.35f;
        }
        world->stepCharacterControllers(dt, wish, jump);
    } else if (canFly) {
        auto down=[&](int k){return glfwGetKey(window,k)==GLFW_PRESS?1.f:0.f;};
        float speed=camera->MovementSpeed*(down(GLFW_KEY_LEFT_SHIFT)?2.4f:1.f);
        glm::vec3 direction=camera->Front*(down(GLFW_KEY_W)-down(GLFW_KEY_S))+
            camera->Right*(down(GLFW_KEY_D)-down(GLFW_KEY_A))+
            camera->WorldUp*(down(GLFW_KEY_SPACE)-down(GLFW_KEY_LEFT_CONTROL));
        const auto desired=direction*(speed/std::max(1.f,glm::length(direction)));
        // Integral of the exponential response, independent of editor frame rate.
        const float h=std::min(dt,.08f),rate=glm::dot(direction,direction)>0?17.f:25.f;
        const float f=1.f-std::exp(-rate*h);
        camera->Position+=desired*h+(editorFlyVelocity-desired)*(f/rate);
        editorFlyVelocity+=(desired-editorFlyVelocity)*f;
    }else editorFlyVelocity={0.f,0.f,0.f};
}

void Engine::captureCursor(bool captured){
    cameraMode=captured;firstMouse=true;
    if(!options.headless())
        glfwSetInputMode(window,GLFW_CURSOR,captured?GLFW_CURSOR_DISABLED:GLFW_CURSOR_NORMAL);
}

void Engine::startView(){
    lua->setViewRay(camera->Position,camera->Front);
    previewWalker=0;pausedCursor=false;
    bool hasCamera=false,interactiveUI=false;
    int player=0;
    for(auto& o:world->getObjects()){
        if((!o.character.enabled && !o.camera.enabled && !o.ui.enabled) || !world->isGloballyActive(o.id))continue;
        if(!player && o.character.enabled)player=o.id;
        hasCamera|=o.camera.enabled && o.camera.isMainCamera;
        interactiveUI|=o.ui.enabled && o.ui.visible && o.ui.type==UIElementType::Button;
    }
    if(!player && !hasCamera && !interactiveUI && world->getGravity().y<-.01f){
        glm::vec3 center{};
        constexpr float height=1.76f,radius=.30f;
        if(world->findStandingPosition(camera->Position,height,radius,center)){
            auto* walker=world->createObject("Preview controller",ObjectShape::Empty,center,glm::vec3(1));
            player=previewWalker=walker->id;
            auto& cc=walker->character;
            cc.height=height;cc.radius=radius;
            cc.gravity=std::max(9.81f,-world->getGravity().y);
            cc.moveSpeed=3.35f;cc.jumpForce=4.2f;
            cc.physicsToolsEnabled=false;
            world->enableCharacterController(*walker);
        }
    }
    if(player && !hasCamera){
        auto* actor=world->findById(player);
        auto scale=std::max(.0001f,glm::length(glm::vec3(world->getWorldMatrix(player)[1])));
        float eye=std::max(0.f,.5f*actor->character.height-.155f)/scale;
        auto* view=world->createObject("Preview camera",ObjectShape::Empty,{0,eye,0},glm::vec3(1),player);
        view->camera.enabled=view->camera.isMainCamera=true;
        view->camera.fov=std::clamp(camera->Zoom,35.f,100.f);
        view->camera.nearPlane=.035f;
        view->camera.mouseSensitivity=.1f;
    }
    editorFlyVelocity={0.f,0.f,0.f};
    captureCursor(player || (!hasCamera && !interactiveUI) || (standaloneMode && !interactiveUI));
    if(editor && !interactiveUI){
        if(previewWalker)
            editor->setStatusMessage("Walk   WASD     Jump   Space     Cursor   Tab     Stop   Esc",false);
        else if(!hasCamera && !player)
            editor->setStatusMessage("Fly   WASD     Cursor   Tab     Stop   Esc",false);
    }
}

void Engine::restoreEditorSession(){
    audio->stopAll();
    if(auto* env=renderer->getEnvironment()){
        if(auto* rig=env->viewRig())rig->hide();
    }
    world->releaseGrab();
    if(prePlayCamera)*camera=*prePlayCamera;
    renderer->getSettings()=prePlaySettings;
    world->restoreSnapshot(prePlaySnapshot);
    if(!prePlayScene.empty())project->restoreActiveScene(prePlayScene);
    prePlayScene.clear();sceneSeconds=prePlaySeconds;
    previewWalker=0;pausedCursor=false;
    renderer->prepareEnvironment({},options.textureLimit);
    lua->resetObjectScripts();
    if(gameUI)gameUI->clearRuntime();
    renderer->syncEnvironment(*world);
    renderer->resetHistory();
    isPlaying=cameraMode=smoothCamInit=prevUiMouseDown=false;
    showUI=firstMouse=true;
    scrollDelta=0;editorFlyVelocity=glm::vec3(0);
    captureCursor(false);
    prePlaySnapshot={};prePlayCamera.reset();
}

void Engine::run() {
    if(glfwWindowShouldClose(window))return;
    float lastTime = static_cast<float>(glfwGetTime());
    float titleTimer = 0.0f;
    int frameCount = 0;


    while (true) {
        if(!standaloneMode && editor && editor->closeRequested())break;
        if(glfwWindowShouldClose(window)){
            if(standaloneMode || options.headless() || !editor || editor->mayClose())break;
            if(isPlaying)restoreEditorSession();
            glfwSetWindowShouldClose(window,GLFW_FALSE);
            showUI=true;cameraMode=false;firstMouse=true;
            glfwSetInputMode(window,GLFW_CURSOR,GLFW_CURSOR_NORMAL);
        }
        float now = static_cast<float>(glfwGetTime());
        float dt = now - lastTime;
        dt=std::clamp(dt,0.f,.2f);
        lastTime = now;
        if(options.headless() && !options.benchmark) {
            dt=1.f/options.fps;
        }

        if (!standaloneMode) {
            ++frameCount;
            titleTimer += dt;
            if (titleTimer >= 0.25f) {
                const auto& info = project->getProject();
                auto title = "Flux3D Engine v1.1.0 | " + info.name + " | " + info.activeScene +
                    " | " + std::to_string(int(frameCount / titleTimer + .5f)) + " FPS";
                glfwSetWindowTitle(window, title.c_str());
                frameCount = 0;
                titleTimer = 0.f;
            }
        }

        renderer->prepareEnvironment({},options.textureLimit);
        renderer->bindCollisions(*world);
        const bool freeze=!standaloneMode && isPlaying && editor && editor->freezeSimulation();
        if(freeze && cameraMode){pausedCursor=true;captureCursor(false);}
        if(!freeze && pausedCursor && !(editor && editor->advanceTick())){
            pausedCursor=false;captureCursor(true);
        }
        if(editor && isPlaying && editor->advanceTick())dt=float(World::tickSeconds);
        if(!freeze)sceneSeconds+=double(dt);
        now=float(sceneSeconds);
        processInput(freeze?0.f:dt);
        if(!freeze){
            world->stepParticles(dt);
            world->updateDecals(dt);
        }

        bool useEditorUI = !standaloneMode && showUI;
        int renderW = useEditorUI ? std::max(1, editor->getViewportSize().x) : std::max(1, scrWidth);
        int renderH = useEditorUI ? std::max(1, editor->getViewportSize().y) : std::max(1, scrHeight);

        bool wantText = (!standaloneMode && editor && editor->isWantTextInput());
        double mx = 0.0, my = 0.0;
        glfwGetCursorPos(window, &mx, &my);
        bool uiMouseDown = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
        bool uiMouseClicked = uiMouseDown && !prevUiMouseDown;
        if(uiMouseClicked && previewWalker && !cameraMode && !freeze && editor && editor->isViewportHovered() && !wantText){
            const auto upper=editor->getViewportImageMin();
            const auto size=editor->getViewportSize();
            if(mx>=upper.x && my>=upper.y && mx<upper.x+size.x && my<upper.y+size.y)
                captureCursor(true);
        }
        prevUiMouseDown = uiMouseDown;
        float localMouseX = static_cast<float>(mx);
        float localMouseY = static_cast<float>(my);
        if (useEditorUI) {
            glm::vec2 vpMin = editor->getViewportImageMin();
            localMouseX -= vpMin.x;
            localMouseY -= vpMin.y;
        }
        bool allowUiInput = isPlaying && !cameraMode && !wantText &&
                            (standaloneMode || !useEditorUI || editor->isViewportHovered());
        bool uiConsumed = false;
        if (gameUI) {
            uiConsumed = gameUI->updateInput(*world, renderW, renderH, localMouseX, localMouseY,
                                             uiMouseDown, uiMouseClicked, allowUiInput);
        }

        if (isPlaying && !freeze) {
            bool hasActiveChar = false;
            SceneObject* mainCamObj = nullptr;
            for (auto& o : world->getObjectsMutable()) {
                if((!o.character.enabled && !o.camera.enabled) || !world->isGloballyActive(o.id))continue;
                if (o.character.enabled) hasActiveChar = true;
                if (!mainCamObj && o.camera.enabled && o.camera.isMainCamera) mainCamObj = &o;
            }

            if (hasActiveChar) {
                glm::vec3 grabPos = camera->Position;
                glm::vec3 grabFront = camera->Front;
                if (mainCamObj) {
                    grabPos = world->getWorldPosition(mainCamObj->id);
                    bool charParent = false;
                    if (mainCamObj->parentId != 0) {
                        const SceneObject* p = world->findById(mainCamObj->parentId);
                        if (p && p->character.enabled) charParent = true;
                    }
                    float yawDeg = charParent ? (camera->Yaw + mainCamObj->rotation.y) : (mainCamObj->rotation.y - 90.0f);
                    float pitchDeg = charParent ? std::clamp(camera->Pitch + mainCamObj->rotation.x, -89.0f, 89.0f)
                                                : std::clamp(mainCamObj->rotation.x, -89.0f, 89.0f);
                    float pRad = glm::radians(pitchDeg);
                    float yRad = glm::radians(yawDeg);
                    grabFront = glm::normalize(glm::vec3(std::cos(yRad) * std::cos(pRad),
                                                         std::sin(pRad),
                                                         std::sin(yRad) * std::cos(pRad)));
                }
                bool canGrabInput = !wantText && (standaloneMode || cameraMode || (editor && editor->isViewportHovered()));
                bool rmbDown = canGrabInput && (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
                bool lmbDown = canGrabInput && !uiConsumed && (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
                float gScroll = scrollDelta;
                scrollDelta = 0.0f;
                world->updateCharacterGrab(grabPos, grabFront, rmbDown, lmbDown, gScroll, dt);
            } else {
                scrollDelta = 0.0f;
            }

            lua->callUpdate(dt);
            lua->updateObjectScripts(*world, project->getScriptsDir(), dt);
            if (gameUI) {
                lua->dispatchUIClicks(gameUI->consumeClickedIds());
            }
            world->stepPhysics(dt);
            lua->dispatchCollisions(*world, world->getRecentCollisions());

            std::string nextScene = lua->consumePendingSceneLoad();
            if (!nextScene.empty()) {
                if (project->loadScene(nextScene, *world, renderer->getSettings())) {
                    renderer->prepareEnvironment({},options.textureLimit);
                    renderer->syncEnvironment(*world);
                    project->initialView(*camera,renderer->getSettings());
                    audio->stopAll();
                    startView();sceneSeconds=0;
                    lua->resetObjectScripts();
                    if (gameUI) gameUI->clearRuntime();
                    smoothCamInit = false;
                    lua->appendLog("[Lua] Loaded scene: " + nextScene);
                } else {
                    lua->appendLog("[Lua Error] Scene not found: " + nextScene);
                }
            }
        } else {
            if (gameUI) gameUI->consumeClickedIds();
            scrollDelta = 0.0f;
        }

        // Select active camera (Main CameraComponent in Play/Standalone mode, or Editor camera)
        Camera* renderCam = camera.get();
        Camera gameCam;
        const CameraComponent* activeCamComp = nullptr;
        if (isPlaying) {
            SceneObject* camObj = nullptr;
            for (auto& obj : world->getObjectsMutable()) {
                if (obj.camera.enabled && world->isGloballyActive(obj.id) && obj.camera.isMainCamera) {
                    camObj = &obj;
                    break;
                }
            }
            if (camObj) {
                CameraComponent& cc = camObj->camera;
                activeCamComp = &cc;
                glm::vec3 targetPos(world->getRenderMatrix(camObj->id)[3]);

                bool charParent = false;
                if (camObj->parentId != 0) {
                    const SceneObject* p = world->findById(camObj->parentId);
                    if (p && p->character.enabled) charParent = true;
                }

                float yawDeg = charParent ? (camera->Yaw + camObj->rotation.y) : (camObj->rotation.y - 90.0f);
                float pitchDeg = charParent ? std::clamp(camera->Pitch + camObj->rotation.x, -89.0f, 89.0f)
                                            : std::clamp(camObj->rotation.x, -89.0f, 89.0f);

                float pitchRad = glm::radians(pitchDeg);
                float yawRad = glm::radians(yawDeg);
                glm::vec3 targetFront;
                targetFront.x = std::cos(yawRad) * std::cos(pitchRad);
                targetFront.y = std::sin(pitchRad);
                targetFront.z = std::sin(yawRad) * std::cos(pitchRad);
                targetFront = glm::normalize(targetFront);

                if (cc.smoothFollow > 0.001f) {
                    if (!smoothCamInit) {
                        smoothCamPos = targetPos;
                        smoothCamFront = targetFront;
                        smoothCamInit = true;
                    } else {
                        float t = 1.0f - std::exp(-(freeze?0.f:dt) * cc.smoothFollow);
                        smoothCamPos = glm::mix(smoothCamPos, targetPos, t);
                        glm::vec3 f = glm::mix(smoothCamFront, targetFront, t);
                        smoothCamFront = (glm::length(f) > 0.0001f) ? glm::normalize(f) : targetFront;
                    }
                } else {
                    smoothCamPos = targetPos;
                    smoothCamFront = targetFront;
                    smoothCamInit = true;
                }

                gameCam.Position = smoothCamPos;
                gameCam.Front = smoothCamFront;
                gameCam.Yaw = yawDeg;
                gameCam.Pitch = pitchDeg;
                gameCam.Zoom = cc.fov;

                glm::vec3 worldUp = glm::vec3(0.0f, 1.0f, 0.0f);
                float totalRoll = cc.roll + camObj->rotation.z;
                if (std::abs(totalRoll) > 0.001f) {
                    glm::mat4 rollMat = glm::rotate(glm::mat4(1.0f), glm::radians(totalRoll), gameCam.Front);
                    worldUp = glm::vec3(rollMat * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f));
                }
                gameCam.Right = glm::normalize(glm::cross(gameCam.Front, worldUp));
                gameCam.Up = glm::normalize(glm::cross(gameCam.Right, gameCam.Front));

                if (cc.shakeIntensity > 0.001f) {
                    float shakeX = std::sin(now * 47.3f) * cc.shakeIntensity * 0.08f;
                    float shakeY = std::cos(now * 59.1f) * cc.shakeIntensity * 0.08f;
                    gameCam.Position += gameCam.Right * shakeX + gameCam.Up * shakeY;
                    cc.shakeIntensity = std::max(0.0f, cc.shakeIntensity - std::max(0.1f, cc.shakeDecay) * (freeze?0.f:dt));
                }

                renderCam = &gameCam;
            }
        } else {
            int edSelId = editor ? editor->getSelectedObjectId() : 0;
            if (edSelId != 0) {
                if (const auto* sel = world->findById(edSelId)) {
                    if (sel->active && sel->camera.enabled && sel->camera.previewInEditor) {
                        activeCamComp = &sel->camera;
                    }
                }
            }
            if (!activeCamComp) {
                for (const auto& obj : world->getObjects()) {
                    if (obj.camera.enabled && world->isGloballyActive(obj.id) && obj.camera.isMainCamera && obj.camera.previewInEditor) {
                        activeCamComp = &obj.camera;
                        break;
                    }
                }
            }
        }

        if (audio) audio->updateListener(renderCam->Position, renderCam->Front, renderCam->Up);

        lua->setViewRay(renderCam->Position,renderCam->Front);
        int selId = (useEditorUI && !isPlaying) ? editor->getSelectedObjectId() : 0;
        int gizMode = useEditorUI ? static_cast<int>(editor->getGizmoMode()) : 0;
        int gizAxis = useEditorUI ? editor->getDraggingAxis() : -1;
        bool drawGrid = useEditorUI && !isPlaying && renderer->getSettings().showEditorGrid;
        renderer->render(*world, *renderCam, now, renderW, renderH, useEditorUI, selId, gizMode, gizAxis, drawGrid,
                         useEditorUI && !isPlaying, activeCamComp, gameUI.get(), captureFBO);

        if (!standaloneMode) {
            if (showUI) {
                glViewport(0, 0, scrWidth, scrHeight);
                glClearColor(0.10f, 0.10f, 0.10f, 1.0f);
                glClear(GL_COLOR_BUFFER_BIT);
            }
            bool prevPlay = isPlaying;
            editor->finishFrame();
            editor->render(*world, *renderer, *lua, *project, *renderCam, scrWidth, scrHeight, showUI, isPlaying);
            if(!prevPlay && isPlaying){
                prePlaySettings=renderer->getSettings();
                prePlayScene=project->getProject().activeScene;
                prePlaySeconds=sceneSeconds;sceneSeconds=0;
                renderer->getSettings().diagnostic=0;
                renderer->getSettings().compareGrade=false;
                renderer->resetHistory();
                prePlayCamera=std::make_unique<Camera>(*camera);
            }
            if (!prevPlay && isPlaying) {
                prePlaySnapshot = world->captureSnapshot();
                lua->resetObjectScripts();
                if (gameUI) gameUI->clearRuntime();
                smoothCamInit = false;
                scrollDelta = 0.0f;
                prevUiMouseDown = false;
                startView();
                lua->appendLog("[Play] Simulation started (snapshot saved).");
            } else if (prevPlay && !isPlaying) {
                restoreEditorSession();
                lua->appendLog("[Stop] Restored pre-play scene.");
            }
        }

        if (options.headless() || capture.screenshot) {
            glBindFramebuffer(GL_READ_FRAMEBUFFER, captureFBO);
            glReadBuffer(captureFBO ? GL_COLOR_ATTACHMENT0 : GL_BACK);
            if (capture.record(options,scrWidth,scrHeight)) break;
        }
        if (!options.headless()) glfwSwapBuffers(window);
        glfwPollEvents();
    }
}

void Engine::shutdown() {
    if (shutdownDone) return;
    shutdownDone = true;

    if (editor && !standaloneMode) {
        if (project && !project->getProject().rootDir.empty() && !options.headless()) editor->saveLayout(project->getProject().rootDir);
        editor->shutdown();
    }
    if (lua) lua->shutdown();
    if (gameUI) gameUI->shutdown();
    if (audio) audio->shutdown();
    if (renderer) renderer->shutdown();
    if (world) world->shutdown();

    editor.reset();
    project.reset();
    lua.reset();
    gameUI.reset();
    audio.reset();
    renderer.reset();
    world.reset();
    camera.reset();

    if (window) {
        if (captureFBO) glDeleteFramebuffers(1, &captureFBO);
        if (captureColor) glDeleteRenderbuffers(1, &captureColor);
        glfwDestroyWindow(window);
        window = nullptr;
        glfwTerminate();
    }
}

} // namespace Flux
