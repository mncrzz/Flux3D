#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <filesystem>
#include <string>

// This front end has a static CRT. DLLs stay beside the editor and player.
int WINAPI wWinMain(HINSTANCE,HINSTANCE,PWSTR tail,int){
    namespace fs=std::filesystem;
    wchar_t file[32768]{};
    auto count=GetModuleFileNameW(nullptr,file,32768);
    if(!count || count>=32768)return 1;
    auto root=fs::path(file).parent_path();
    auto host=root/L"Engine"/L"Bin"/L"FluxStudio.exe";
    if(!fs::exists(host))host=root/L"FluxStudio.exe"; // Launch from an uninstalled CMake build
    std::wstring cmd=L"\""+host.wstring()+L"\" "+tail;
    STARTUPINFOW startup{};
    startup.cb=sizeof(startup);
    PROCESS_INFORMATION process{};
    auto dir=fs::is_directory(root/L"Engine"/L"shaders")?root:fs::current_path();
    if(!CreateProcessW(host.c_str(),cmd.data(),nullptr,nullptr,TRUE,CREATE_NO_WINDOW,nullptr,
                       dir.c_str(),&startup,&process)){
        MessageBoxW(nullptr,L"Could not open Engine\\Bin\\FluxStudio.exe. Build or reinstall Flux.",
                    L"Flux",MB_OK|MB_ICONERROR);
        return 1;
    }
    CloseHandle(process.hThread);
    WaitForSingleObject(process.hProcess,INFINITE);
    DWORD code=1;GetExitCodeProcess(process.hProcess,&code);
    CloseHandle(process.hProcess);return int(code);
}
