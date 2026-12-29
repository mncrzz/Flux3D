# Flux3D

[![GitHub release](https://img.shields.io/github/v/release/mncrzz/Flux3D?style=flat-square&label=release&color=0284c7)](https://github.com/mncrzz/Flux3D/releases/latest)
[![Windows x64](https://img.shields.io/badge/Windows-x64-0284c7?style=flat-square)](https://github.com/mncrzz/Flux3D/releases/latest)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-334155?style=flat-square)](CMakeLists.txt)
[![OpenGL 3.3](https://img.shields.io/badge/OpenGL-3.3-334155?style=flat-square)](Engine/src/renderer)
[![Lua 5.4](https://img.shields.io/badge/Lua-5.4-334155?style=flat-square)](Engine/src/scripting)
[![LGPL 2.1](https://img.shields.io/badge/license-LGPL--2.1-334155?style=flat-square)](LICENSE.txt)

Flux3D is a 3D game engine written in C++ for Windows x64. It includes a scene editor, a visual shader editor, Bullet physics and Lua scripting. Developed by **@meteor_dev**.

[Download for Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.1.0/Flux3D-1.1.0-Windows-x64.zip) · [Русский](#русский) · [Release notes](https://github.com/mncrzz/Flux3D/releases/tag/v1.1.0)

![Foundry 07 running in the Flux3D player](Engine/docs/foundry.png)

## Explore Foundry 07

Open **Foundry 07** in the Windows bundle and press **Play**. Walk with **WASD**, aim with the right mouse button and fire with the left. Press **G** to raise the eight steel targets. Foundry needs BC7 texture support (BPTC).

- Open **Models → All parts** to browse 4,617 individual parts. **Locate** frames an existing instance. **File → New scene → Empty + current model library** starts a new layout with the same meshes and materials.
- Press **Ctrl+K** and type `Range.lua` to edit the controller. Drag **Steel target** from **Project → Prefabs** to add another working target.
- [Project files and rebuild guide](Samples/Foundry) · [Standalone demo](https://github.com/mncrzz/Flux3D/releases/download/v1.1.0/Foundry-07-Windows-x64.zip)

The Git checkout includes the scene, scripts, prefabs, target meshes and authoring tools. Restore the large assets from the matching Windows ZIP using [the sample instructions](Samples/Foundry/README.md).

## Make a small game

1. Choose **Сбор сфер** in the launcher or **File → New project → Pickup run** in the editor.
2. Open `Game.lua` with **Ctrl+K**. Change `radius`, save and press **Play**. Move the blue pickups or add a sphere named `Pickup` to change the course.
3. Choose **Build**, select **Create ZIP for sharing** and click **Build player**. Share the ZIP in **File → Open builds folder**. The recipient extracts it and runs the game EXE. The ZIP includes the project's Assets folder.

## Try Studio

![Studio in Flux3D with the rendering inspector and material browser](Engine/docs/editor.png)

Extract the entire Windows archive into a writable folder. Run `Flux3D.exe` and open **Studio**. The editor requires an OpenGL 3.3 driver.

1. Drag a material from **Project** onto a sphere. Double-click a material to edit it in the shader graph.
2. Press **Ctrl+K**, search for `Exposure` and press **Enter**. Pin the setting to keep it in **Pinned**.
3. Open **HUD** to choose which viewport widgets to show. Drag a widget to move it.
4. Press **Play** to test the scene. **Esc** or **Stop** restores the scene. Use **Build** to export a standalone player.

## Build from source

Use PowerShell at the repository root with CMake, Visual Studio C++ tools for x64 and a Windows SDK. Tested with Visual Studio 2026.

```powershell
cmake -S . -B .flux/Build -A x64 "-DCMAKE_INSTALL_PREFIX=$($PWD.Path)"
cmake --build .flux/Build --config Release --parallel
ctest --test-dir .flux/Build -C Release --output-on-failure
cmake --install .flux/Build --config Release
.\Flux3D.exe --new-project Studio studio
.\Flux3D.exe
```

Create Studio once. Reopen it with `Flux3D.exe --project Projects/Studio`. Other templates are `empty`, `game` and `orbit`. Keep assets inside your project's `Assets` folder for portability.

The build uses C++17, OpenGL, Dear ImGui, Bullet, Assimp and Lua. Windows x64 dependencies are bundled in `Engine/libs`. To test and package a Release build, run `python -B Engine/tools/portable.py` with Python 3.12 in a Windows desktop session. The script tests the extracted editor and exported player before writing the ZIP to `Releases`. Add `--with-foundry` after restoring the sample to build both Windows archives.

[License](LICENSE.txt) · [Third-party notices](Engine/THIRD_PARTY.txt) · [Fonts](Engine/fonts)

## Русский

Flux3D — игровой 3D-движок на C++ для Windows x64. В движок встроены редактор сцен, визуальный редактор шейдеров, физика Bullet и поддержка скриптов на Lua. Разработчик — **@meteor_dev**.

## Запуск

Распакуйте [архив Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.1.0/Flux3D-1.1.0-Windows-x64.zip) в доступную для записи папку. Запустите `Flux3D.exe` и выберите Foundry 07 или Studio. Нужен драйвер с поддержкой OpenGL 3.3. [Быстрый старт](Engine/docs/START.txt) описывает управление и сборку игры.

- Выберите объект в сцене или в Hierarchy. Перетаскивайте материалы из Project на объект.
- Нажмите Ctrl+K, введите `Exposure` и нажмите Enter. Булавка рядом с полем добавляет его в Pinned.
- В меню HUD можно отключить любой виджет. Чтобы переместить виджет, перетащите его мышью.
- Нажмите Play для проверки сцены. Esc или Stop возвращает исходное состояние.

## Завод Foundry 07

Откройте **Foundry 07 → Play**. Клавиши **1–4** переключают модели, **R** перезаряжает, **F** включает фонарик, **H** убирает оружие. Попадание откидывает стальной диск. Нажмите **G**, чтобы поднять мишени. Для материалов завода требуется поддержка BC7 (BPTC).

В **Models → All parts** доступны 4 617 деталей. Выберите **File → New scene → Empty + current model library**, найдите нужную категорию и нажмите **Add missing**. Так можно собрать свою планировку. Модели мишеней хранятся в OBJ, игровая логика написана на Lua. [Пошаговая сборка и исходники Foundry](Samples/Foundry/README.md#как-устроен-проект).

[Только игра для Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.1.0/Foundry-07-Windows-x64.zip) запускается после распаковки через **Foundry 07.exe**.

## Первая игра

В стартовом окне выберите **Сбор сфер**. Откройте `Game.lua` через **Ctrl+K** и измените радиус подбора `radius`. Сохраните изменения и нажмите **Play**. Для отправки игры нажмите **Build**, включите **Create ZIP for sharing** и выберите **Build player**. Архив появится в папке **Builds** проекта. В него попадёт всё содержимое `Assets`.

Те же действия доступны из командной строки после установки сборки.

```powershell
.\Flux3D.exe --new-project "Моя игра" game
.\Flux3D.exe --project "Projects/Моя игра"
.\Flux3D.exe --build-project "Projects/Моя игра" "Моя игра" --zip
```

## Сборка из исходников

Понадобятся CMake, Visual Studio с инструментами C++ для x64 и Windows SDK. Проверено на Visual Studio 2026. Команды выполняются из корня репозитория в PowerShell.

```powershell
cmake -S . -B .flux/Build -A x64 "-DCMAKE_INSTALL_PREFIX=$($PWD.Path)"
cmake --build .flux/Build --config Release --parallel
ctest --test-dir .flux/Build -C Release --output-on-failure
cmake --install .flux/Build --config Release
.\Flux3D.exe --new-project Studio studio
.\Flux3D.exe
```

Создавайте Studio один раз. Чтобы открыть существующий проект напрямую, используйте `Flux3D.exe --project Projects/Studio`. Шаблоны для `--new-project` — `empty`, `studio`, `orbit`, `game`.

Проект использует C++17, OpenGL, Dear ImGui, Bullet, Assimp и Lua. В `Engine/libs` лежат локальные зависимости, включая готовые библиотеки Windows x64. Сборка из этого дерева не скачивает пакеты. Подробности и уведомления о лицензиях находятся в [THIRD_PARTY.txt](Engine/THIRD_PARTY.txt) и [fonts](Engine/fonts).

## Проверка выпуска

Для упаковки нужна стандартная библиотека Python 3.12. После сборки Release запустите в корне проекта

```powershell
python -B Engine/tools/portable.py
```

Чтобы включить завод и собрать отдельное демо, восстановите его ресурсы по [инструкции](Samples/Foundry) и добавьте флаг `--with-foundry`. Скрипт создаёт Studio с нуля, проверяет распаковку, ввод в редакторе, переход в Play, сборку и запуск отдельной игры. Для графических проверок нужен сеанс Windows с OpenGL. Итоговый архив появится в `Releases`. Флаг `--check-only` оставляет тестовую копию в `.flux/QA`.

## Структура

| Каталог | Назначение |
| --- | --- |
| `Engine/src/editor` | Панели, инспектор, граф материалов, редакторы Lua и GLSL |
| `Engine/src/core` | Запуск, цикл кадра, ввод и управление Play |
| `Engine/src/renderer`, `Engine/shaders` | Рендер сцены, материалы, постобработка и метрики |
| `Engine/src/scene` | Объекты, компоненты, иерархия и физика |
| `Engine/tests` | Тесты редактора кода, физики и графов материалов |
| `Samples/Foundry` | Сцена завода, скрипты, префабы, модели и инструменты |
| `Projects` | Локальные проекты. Шаблон создаётся при первом запуске по выбору пользователя |

При переносе проекта храните модели, связанные текстуры и аудио внутри его папки `Assets`. Внешние абсолютные пути зависят от компьютера. Крупные бинарные ресурсы завода входят в Windows ZIP. Сцена хранится в репозитории в текстовом виде.

[Лицензия Flux3D — LGPL 2.1](LICENSE.txt)

