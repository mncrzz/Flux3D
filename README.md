# Flux3D

Flux3D is a 3D game engine written in C++ for Windows x64. It includes a scene editor, a visual shader editor, Bullet physics and Lua scripting. Developed by **@meteor_dev**.

[Download for Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.0.0/Flux3D-1.0.0-Windows-x64.zip) · [Русский](#русский) · [Release notes](https://github.com/mncrzz/Flux3D/releases/tag/v1.0.0)

![Studio in Flux3D with the rendering inspector and material browser](Engine/docs/editor.png)

## Try Studio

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

Create Studio once. Reopen it with `Flux3D.exe --project Projects/Studio`. Other templates are `empty` and `orbit`. Keep assets inside your project's `Assets` folder for portability.

The build uses C++17, OpenGL, Dear ImGui, Bullet, Assimp and Lua. Windows x64 dependencies are bundled in `Engine/libs`. To test and package a Release build, run `python -B Engine/tools/portable.py` with Python 3.12 in a Windows desktop session. The script tests the extracted editor and exported player before writing the ZIP to `Releases`.

[License](LICENSE.txt) · [Third-party notices](Engine/THIRD_PARTY.txt) · [Fonts](Engine/fonts)

## Русский

Flux3D — игровой 3D-движок на C++ для Windows x64. В движок встроены редактор сцен, визуальный редактор шейдеров, физика Bullet и поддержка скриптов на Lua. Разработчик — **@meteor_dev**.

## Запуск

Распакуйте [архив Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.0.0/Flux3D-1.0.0-Windows-x64.zip) в доступную для записи папку. Запустите `Flux3D.exe` и откройте Studio. Нужен драйвер с поддержкой OpenGL 3.3. [Быстрый старт](Engine/docs/START.txt) описывает управление и сборку игры.

- Выберите объект в сцене или в Hierarchy. Перетаскивайте материалы из Project на объект.
- Нажмите Ctrl+K, введите `Exposure` и нажмите Enter. Булавка рядом с полем добавляет его в Pinned.
- В меню HUD можно отключить любой виджет. Чтобы переместить виджет, перетащите его мышью.
- Нажмите Play для проверки сцены. Esc или Stop возвращает исходное состояние.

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

Создавайте Studio один раз. Чтобы открыть существующий проект напрямую, используйте `Flux3D.exe --project Projects/Studio`. Шаблоны для `--new-project` — `empty`, `studio`, `orbit`.

Проект использует C++17, OpenGL, Dear ImGui, Bullet, Assimp и Lua. В `Engine/libs` лежат локальные зависимости, включая готовые библиотеки Windows x64. Сборка из этого дерева не скачивает пакеты. Подробности и уведомления о лицензиях находятся в [THIRD_PARTY.txt](Engine/THIRD_PARTY.txt) и [fonts](Engine/fonts).

## Проверка выпуска

Для упаковки нужна стандартная библиотека Python 3.12. После сборки Release запустите в корне проекта

```powershell
python -B Engine/tools/portable.py
```

Скрипт создаёт Studio с нуля, проверяет распаковку, ввод в редакторе, переход в Play, сборку и запуск отдельной игры. Для графических проверок нужен сеанс Windows с OpenGL. Итоговый архив появится в `Releases`. Флаг `--check-only` оставляет тестовую копию в `.flux/QA`.

## Структура

| Каталог | Назначение |
| --- | --- |
| `Engine/src/editor` | Панели, инспектор, граф материалов, редакторы Lua и GLSL |
| `Engine/src/core` | Запуск, цикл кадра, ввод и управление Play |
| `Engine/src/renderer`, `Engine/shaders` | Рендер сцены, материалы, постобработка и метрики |
| `Engine/src/scene` | Объекты, компоненты, иерархия и физика |
| `Engine/tests` | Тесты редактора кода, физики и графов материалов |
| `Projects` | Локальные проекты. Шаблон создаётся при первом запуске по выбору пользователя |

При переносе проекта храните модели, связанные текстуры и аудио внутри его папки `Assets`. Внешние абсолютные пути зависят от компьютера. Большие сцены и локальные настройки не входят в репозиторий.

[Лицензия Flux3D — LGPL 2.1](LICENSE.txt)

