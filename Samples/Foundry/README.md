# Foundry 07

[Flux3D for Windows x64](https://github.com/mncrzz/Flux3D/releases/download/v1.1.0/Flux3D-1.1.0-Windows-x64.zip) includes the complete, editable project in `Projects/Foundry`. Open **Foundry 07** and press **Play**. The first-person controller lives in [Range.lua](Assets/Scripts/Range.lua). Press **Ctrl+K** and type `Range.lua` to edit it.

**From a source checkout**, download the Windows ZIP into the repository root and run the two commands below after building Flux3D. The first command restores the large assets from your local archive, checks them against [assets.sha256](assets.sha256) and leaves modified files alone. Python 3.12 is only needed for the optional tools.

```powershell
python -B Samples/Foundry/Tools/restore.py Flux3D-1.1.0-Windows-x64.zip
.\Flux3D.exe --project Samples/Foundry
```

**Build your own hall** with **File → New scene → Empty + current model library**. Toggle **Models → All parts**. Search for `Main floor`, then click **At source**. **Add missing** places the filtered parts in their original positions and groups them by category. Clear the search to assemble the entire building. Drag **Range controller** once and **Steel target** as many times as needed from **Project → Prefabs**. Press **Play** to try your layout.

## Как устроен проект

| Файл | Что можно менять |
| --- | --- |
| [Hall.fluxscene](Assets/Scenes/Hall.fluxscene) | Группы, объекты, трансформации, коллизии, свет и компоненты |
| [Hall.views](Settings/Hall.views) | Позицию и направление камеры при запуске задаёт первая строка |
| [Range.lua](Assets/Scripts/Range.lua) | Управление, позы, темп анимаций, отдачу, проверку попаданий, счёт, звук и HUD |
| [Stand.obj](Assets/Models/Stand.obj), [Disc.obj](Assets/Models/Disc.obj), [Target.mtl](Assets/Models/Target.mtl) | Геометрию стойки, поворотного диска и цвета колец |
| [Steel target](Assets/Prefabs/Steel%20target.fluxprefab) и [Range controller](Assets/Prefabs/Range%20controller.fluxprefab) | Заготовки мишени и контроллера для новых сцен |
| `Assets/Foundry/PBR` | 86 наборов материалов. Файлы `_c` содержат цвет, `_n` нормали, `_m` упакованные свойства поверхности |
| `Assets/Sound` | WAV-файлы эффектов и фонового звука |

В Git хранятся сцена, префабы, код, модели мишеней и инструменты. Геометрия цеха, текстуры, файлы анимационного рига и звук поставляются с Windows ZIP. Если вы скачали исходники, выполните команды выше из корня репозитория.

## Управление

| Действие | Клавиша |
| --- | --- |
| Ходьба, бег, прыжок | WASD, Shift, пробел |
| Выстрел, прицеливание | ЛКМ, ПКМ |
| Выбор модели | 1–4 |
| Перезарядка, осмотр, фонарик | R, I, F |
| Убрать или достать оружие | H |
| Поднять мишени и обнулить счёт | G |
| Освободить мышь в редакторе, завершить Play | Tab, Esc |

## Собрать цех с нуля

1. Откройте **Foundry 07**. Через **File → New scene** выберите **Empty + current model library** и укажите имя. Исходная сцена останется в **File → Open scene**.
2. В **Models** включите **All parts**. Найдите `Main floor` и нажмите **At source**. Для пола первой секции подойдёт деталь № 1. Перетаскивайте объекты мышью или добавляйте целые категории кнопкой **Add missing**. Если удалить запрос, она добавит все недостающие детали здания.
3. Для существующей детали **Locate** выбирает экземпляр в сцене. **W**, **E**, **R** переключают перемещение, поворот и масштаб. **Ctrl+D** создаёт копию. Доступны 4 617 деталей в 14 категориях.
4. На вкладке **Materials** перетащите материал на поверхность. В **Inspector → PBR mesh** можно заменить материал собственным графом. **Export OBJ** сохраняет геометрию с нормалями и UV в `Assets/Models`. Внешнюю правку сохраните под новым именем, затем выберите файл через **Replace mesh**. Назначьте нужный материал в инспекторе.
5. Перетащите на пол один **Range controller** из **Project → Prefabs** и поставьте несколько **Steel target**. Двигайте корневую стойку целиком. Имя дочернего объекта `Steel disc` использует скрипт для подсчёта мишеней. Только попадание в диск приносит очко.
6. Добавьте источники света через **Object**. **Lighting → Baked lighting** включает исходное непрямое освещение. Для новой планировки оставьте его выключенным. Перемещённые части автоматически перестают использовать исходные координаты карты освещения.
7. Нажмите **Ctrl+K**, найдите `Range.lua` и измените начальное значение `slot`. Сохраните через **Ctrl+S** и нажмите **Play**. Через **Shaders** можно править GLSL. Изменения шейдеров сохраняются в `Assets/Shaders` этого проекта.
8. Откройте **Build**, выберите первую сцену, включите **Create ZIP for sharing** и нажмите **Build player**. Для отправки игры используйте ZIP из `Builds`. Получателю нужно распаковать архив целиком.

## Правка модели от первого лица

[rig.py](Tools/rig.py) экспортирует модель в OBJ и записывает правки в отдельный файл. Выберите `g17` для базовой модели с руками или `k24`, `r30`, `p6` для остальных. Команды выполняются из папки проекта.

```powershell
python -B Tools/rig.py g17 Hands.obj
python -B Tools/rig.py g17 Hands.obj --apply Edited.frig
```

Между командами отредактируйте вершины, нормали или UV. Сохраните порядок вершин и треугольников, одну нормаль и одну UV-координату на вершину. Инструмент сохраняет привязку к костям и индексы материалов. Закройте проект, сделайте резервную копию и замените `Assets/Foundry/Range.frig` для `g17` или `Assets/Foundry/Armory.frig` для остальных. Для смены топологии нужна новая привязка вершин к скелету.

[Авторы моделей и текстур](Assets/Foundry/CREDITS.md) · [Код рендера и рига](https://github.com/mncrzz/Flux3D/tree/v1.1.0/Engine/src/renderer) · @meteor_dev
