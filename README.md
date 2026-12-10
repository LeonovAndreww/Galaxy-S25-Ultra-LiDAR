# Galaxy S25 Ultra LiDAR

> Форк [iatethelogs/Galaxy-S25-Ultra-LiDAR](https://github.com/iatethelogs/Galaxy-S25-Ultra-LiDAR). Добавлены глубинное сканирование (ARCore Depth + ToF), запись сырых сканов с пересчётом и исправления трекинга. Подробности — в разделах «Глубинное сканирование» и «Сырые сканы».

3D-сканер для Samsung Galaxy S25 Ultra на основе встроенного ToF-дальномера. Приложение объединяет измерения глубины, данные пространственного трекинга и изображения камеры для построения текстурированной полигональной модели. Все измерения, реконструкция, текстурирование и опциональный нейросетевой инференс выполняются локально на смартфоне.

## Режимы

- **Глубинное сканирование (ARCore + ToF)** — рекомендуемый режим. Плотная глубина ARCore объединяется в объёмную модель, ToF проверяет и поправляет масштаб. Подробнее ниже.
- **Обычное сканирование** — аппаратный ToF 8×8, ARCore, построение сетки в реальном времени. Можно включить галочку «Использовать нейросеть для помощи LiDAR» перед входом в режим. По умолчанию она выключена.
- **Пересчитать сохранённый скан** — заново строит модель по записанным данным, в том числе с нейросетью.
- **Макросканирование** — зарезервированный режим для небольших объектов; пока не реализован.

## Настройки

Смещение основной RGB-камеры относительно ToF задаётся в миллиметрах по осям телефона со стороны экрана: +X вправо, +Y вверх, +Z к экрану. Начальный профиль S25 Ultra: (+16, −18, 0) мм, углы 0°; линейное смещение оценено по расположению модулей на задней панели, глубина и углы задаются пользователем. Параметры внешней калибровки сохраняются на устройстве; преобразование ToF в координаты камеры учитывает обратный вектор смещения и поворот по трём осям.

## Как работает сканер

1. **Получение данных.** Camera2 читает вендорские метаданные Samsung `dofMultiInfo` и `dofMultiData`, из которых извлекаются 64 измерения глубины и временная метка. `ZoneGeometry` переводит глубину Z в XYZ по таблицам углов зон [STMicroelectronics](https://community.st.com/imaging-sensors-49/vl53l5cx-multi-zone-sensor-get-x-y-z-of-points-relative-to-origin-29010). В меню доступна прежняя радиальная модель для сравнения. RGB-кадры сохраняются вместе с параметрами проекции камеры.
2. **Положение телефона.** ARCore и IMU отслеживают перемещение и вращение. По временным меткам измерения сопоставляются с позами; при необходимости поза интерполируется. Кадры с нестабильным трекингом, резким движением и сомнительными расстояниями отбрасываются.
3. **Объединение измерений.** Лучи ToF переводятся в координаты скана. `ScanMap` объединяет повторные наблюдения в пространственной карте surfel, уточняет существующие элементы вдоль нормалей взвешенным усреднением и согласует новые кадры с уже построенной поверхностью. `PlaneMap` накапливает устойчивые плоскости как общие уравнения с ограниченной областью измеренных UV-ячеек (8 мм). Повторные кадры уточняют параметры плоскости и подтверждение существующих ячеек; соседние измерения используют уже существующую вершину, а новые элементы добавляются в ещё не измеренные ячейки. Независимые физические проходы подтверждают поверхность. Подтверждённая зелёная поверхность служит геометрической опорой: повторные выбросы не создают новый слой, а новый выступ внутри её области требует согласованных соседних зон и независимых наблюдений. `EdgeRefinement` уточняет внешние границы плоскостей по согласованному перепаду глубины в соседних зонах с нескольких положений телефона. Подтверждённый край ограничивает отображаемую и итоговую геометрию, не удаляя исходные измерения и не сбрасывая покрытие внутри плоскости. Покрытие привязано к локальным участкам поверхности и показывается от красного до зелёного (пять независимых наблюдений с проверкой остаточной ошибки).
4. **Геометрия.** `SurfaceMesh` строит связные участки триангуляцией Делоне, разделяет слои глубины, согласует высоты соседних измерений, исправляет изолированные провалы и выступы по окружающей поверхности и соединяет границы. `MeshPolish` выполняет двустороннее сглаживание, а `SurfaceRefinement` уточняет существующие вершины по согласованному полю смещений без повторной триангуляции. Вершины подтверждённых плоскостей проецируются на их общее уравнение и сохраняют согласованную геометрию при повторных проходах. При расширении области сканирования сохраняются треугольники подтверждённых участков, новые грани добавляются вне их измеренной области; перекрывающиеся грани удаляются. При построении предпросмотра и завершении сканирования `MeshUnify` соединяет соседние границы, заполняет локальные пропуски существующими вершинами и объединяет близкие граничные вершины, устраняет T-стыки и соединяет согласованные края, после чего удаляются перекрывающиеся грани, заполняются замкнутые внутренние отверстия и выполняется сглаживание с коррекцией локальных выбросов по пространственному окружению. `SpikeFilter` устраняет одиночные пики и провалы, а `WaveFilter` выравнивает групповые неровности по многокольцевой робастной регрессии. Разветвлённые внутренние контуры также проверяются на локальные отверстия; сетка повторно сглаживается после адаптивной детализации. `MeshDetail` адаптивно дробит грани по достоверности: красные крупнее, зелёные мельче; новые вершины корректируются по согласованным измерениям. Базовая топология сохраняется для повторного уточнения. После завершения `FinalRetopology` выполняет отдельную объёмную реконструкцию: растеризация треугольников в адаптивную воксельную сетку, морфологическое замыкание разрывов, сглаживание скалярного поля, выделение крупнейшей связной области, заполнение замкнутых внутренних объёмов и извлечение изоповерхности методом Marching Tetrahedra. Открытая измеренная поверхность становится тонкой замкнутой оболочкой. OBJ использует общие индексы геометрии и отдельные UV-координаты.
5. **Нейросетевая помощь (опционально).** Depth Anything V2 Small оценивает относительную обратную глубину по нескольким сохранённым RGB-кадрам. Предсказания привязываются к подтверждённым физическим измерениям ToF; многовидовое объединение уточняет рельеф, внешние края и пропущенные участки перед ретопологией. Без галочки этот этап полностью пропускается.
6. **Текстуры.** `PhotoMesh` проецирует RGB-кадры 512×384 с параметрами физической камеры, проверяет перекрытия через Z-буфер 256×192 и выбирает основной ракурс по видимости, углу, детализации и резкости. Ракурсы оптимизируются совместно для соседних граней. Экспозиция согласуется по общим видимым 3D-точкам; узкие переходные полосы вдоль границ плавно смешивают фотографии, сохраняя основной ракурс внутри граней. Атлас 3072×3072 заполняется для всех граней; отсутствующие тексели восстанавливаются по соседним наблюдаемым цветам на связной сетке. Текстуры строятся после финального сглаживания и удаления перекрывающихся поверхностей.
7. **Просмотр и экспорт.** Готовую модель можно вращать и масштабировать. Экспортируются PLY и OBJ; при наличии текстуры вместе с OBJ сохраняются MTL и PNG. Файлы находятся в папке «Загрузки».

## Нейросеть

[Depth Anything V2 Small](https://huggingface.co/depth-anything/Depth-Anything-V2-Small) (Apache-2.0) дополняет аппаратный ToF данными о форме поверхности, извлечёнными из RGB-изображений. Инференс выполняется локально через ONNX Runtime Android с использованием NNAPI и резервным выполнением на CPU. Используется [ONNX-версия модели](https://huggingface.co/onnx-community/depth-anything-v2-small).

При включении ИИ сохраняется до 96 разнообразных RGB-кадров. Число кадров для инференса выбирается автоматически по площади поверхности и пространственному размеру сцены (12–96, не больше доступных). Ракурсы отбираются по охвату измеренных участков сцены, пространственному разнообразию и резкости; текстурирование использует до 32 кадров. Входное разрешение модели — 392×294 (при несовместимости — 280×210 или фиксированный размер модели). Масштаб и смещение каждой карты определяются по подтверждённым ToF-точкам, переводя предсказания в метрическую систему координат.

NeuralFusion объединяет метрические карты минимум трёх независимых ракурсов, не смешивая глубины через резкие перепады. Измеренные вершины имеют приоритет; поправки слабоподтверждённой геометрии достигают 22 мм. Внешний контур уточняется только в сторону согласованной поверхности, вдали от достоверных ToF-точек. Внутренние отверстия заполняются новыми гранями при согласии нескольких ракурсов и наличии измеренных соседних участков. В просмотре отображается число согласованных карт, уточнённых вершин, поправок края и добавленных граней.

Веса модели (~99 МБ, FP32) входят в APK. Перед сборкой они загружаются вручную; `build.cmd` проверяет файл по SHA-256. Обработка выполняется без подключения к сети. Нейросеть загружается в память только при включённой нейросетевой помощи.

## Как пользоваться

Выбери «Глубинное сканирование» (или «Обычное»), при желании включи нейросетевую помощь. Нажми «Начать сканирование» и медленно перемещай телефон вокруг объекта. Кнопка «AF» управляет автофокусом. Повторно проходи по красным и жёлтым участкам, пока они не станут зелёными. Затем нажми «Завершить сканирование».

Завершить сканирование можно при любом проценте покрытия. После завершения сразу открывается просмотр с индикатором обработки. Модель можно вращать во время обработки, а сохранение доступно после завершения ретопологии и текстурирования. Системная кнопка «Назад» возвращает в меню.

## Глубинное сканирование

ToF даёт всего 64 точки за кадр, поэтому в этом режиме геометрию строит Depth API ARCore, а ToF служит эталоном расстояния.

1. **Глубина.** Каждые ~90 мс берутся сырая глубина ARCore 160×90 с картой уверенности и сглаженная глубина того же кадра. Пиксели с уверенностью ниже 60/255, на перепадах глубины и дальше 1,2 м отбрасываются; сглаженная глубина заполняет пропуски с весом 0,3. Внутренние параметры берутся из `getTextureIntrinsics()`, поза — из `Camera.getPose()` в системе координат скана.
2. **Масштаб по ToF.** Свежие кадры ToF (сенсор обновляется с частотой 15 Гц, каждое значение повторяется в двух кадрах камеры — повторы пропускаются) сравниваются с глубиной ARCore в тех же направлениях. Кадр учитывается, если разброс отношений внутри него не больше 8 %. Медиана последних 1500 отношений задаёт поправку масштаба, ограниченную ±7 %.
3. **Объёмная модель.** `DepthFusion` — TSDF с вокселем 6 мм в разреженных блоках 8³. В блоке хранится до шести направленных полей (±X, ±Y, ±Z): измерение обновляет те поля, с которыми совпадает нормаль поверхности. Поэтому две стороны тонкого предмета (крышка ноутбука, доска) не гасят друг друга. Память ограничена ~220 МБ.
4. **Поверхность.** Marching Tetrahedra по каждому полю; из совпадающих по нормали кандидатов в ячейке остаётся лучший, противоположные стороны сохраняются обе. Предпросмотр строится раз в 1,3 с с упрощением, финальная модель — в полном разрешении, затем удаляются мелкие обрывки. При включённой галочке нейросети модель дополнительно уточняется Depth Anything V2.
5. **Текстуры и экспорт** — как в обычном режиме.

Пока глубина не появилась, приложение просит плавно поводить телефоном: ARCore оценивает глубину по движению.

## Сырые сканы

Во время каждого сканирования в папку приложения (`Android/data/com.vavin.vl53live/files/raw`) пишется файл `.s25raw`: кадры ToF, глубина ARCore с уверенностью и цветные кадры (JPEG) — всё с позами и параметрами камеры. Хранятся последние 5 сканов.

Кнопка «Пересчитать сохранённый скан» в меню строит модель заново — с нейросетью или без — либо копирует файл в «Загрузки». Если приложение закрылось во время сканирования, пересчитывается всё, что успело записаться. Всю обработку на ПК делает одна команда: `python tools/pipeline.py файл.s25raw папка --colmap путь/к/colmap.exe` — выравнивает позы, строит сетку, чинит пол, по полным 12 Мп фото считает фотограмметрию мелких предметов (COLMAP, нужна видеокарта NVIDIA; около 35 с на фото) и накладывает текстуру из полных фото; без `--colmap` шаг фотограмметрии пропускается. Для своих экспериментов есть `tools/s25raw.py` (Python, NumPy): `python tools/s25raw.py файл.s25raw` выводит сводку, `s25raw.load()` отдаёт все кадры как массивы. `tools/compare_depth.py` сравнивает нейросети глубины (например, Depth Anything V2 Small/Base/Large в ONNX) на фото скана: масштаб подгоняется по половине точек уверенной глубины ARCore, ошибка считается по второй половине.

## Что ещё есть в сенсорах S25 Ultra

- ToF VL53L8 доступен только через вендорские метаданные `samsung.android.control.dofMultiInfo` / `dofMultiData` основной камеры (13×9×4 значений, полезны 8×8; дальность — младшие 13 бит, старшие 3 — флаги). Обновляется с частотой 15 Гц.
- В системе есть скрытая логическая камера 23 (задняя стереопара из физических 56 и 58) с форматом глубины 640×360. Сторонним приложениям она недоступна: открытие возвращает «Unknown camera ID».
- Основная камера 0 — логическая мультикамера, кадры её физических модулей можно получать по отдельности.

## Тесты

`tests\run-surface-regression.cmd` собирает и запускает регрессионные проверки на ПК (JDK 17): синтетические сцены для обработки сетки, `DepthFusion` (коробка на столе — медианная ошибка поверхности 0,24 мм; пластина толщиной 5 мм восстанавливается с обеих сторон), оценка масштаба по ToF, формат сырых сканов.

## Сборка

Требования: Windows, JDK 17, Android SDK Platform 35, Build-Tools 35.0.0, Platform-Tools.

Скачивание модели:

```powershell
New-Item -ItemType Directory -Force .\build\generated\depthAssets | Out-Null
curl.exe -L --fail --connect-timeout 15 --progress-bar "https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/f7421df/onnx/model.onnx" -o ".\build\generated\depthAssets\depth_anything_v2_small.onnx"
```

Сборка:

```powershell
.\build.cmd
```

Установка через ADB:

```powershell
$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
& $adb devices
$apk = (Get-ChildItem .\build\outputs\apk\debug\*.apk | Select-Object -First 1).FullName
& $adb install -r $apk
```


### Поверхностное сканирование (эксперимент)

Отдельный режим `SurfaceAtlas` хранит конечные плоскости и разреженные UV-ячейки (шаг 10–25 мм в зависимости от расстояния), а не накопленное облако точек. Координаты центров 64 зон нужны только при обработке очередного кадра. Соседние зоны объединяются при согласованных нормалях и глубине; за пределами измеренного контура плоскость не продолжается. Повторные кадры уточняют коэффициенты плоскости и покрытие. Зелёный цвет требует пяти разнесённых наблюдений и прямого измерения ячейки. Заполняются одиночные внутренние UV-ячейки и небольшие разрывы границ; большие контуры не закрываются автоматически. Итоговые границы сшиваются, затем выполняется один ограниченный проход сглаживания (до 1,5 мм). Не применяется объёмное утолщение или удаление всех областей кроме крупнейшей. Просмотр, прогресс, наложение фотографий и экспорт сохранены. Нейросеть в этом режиме отключена независимо от галочки. Лимиты: 512 поверхностей, 45 000 ячеек; ARCore остаётся источником позы.

### Diagnosing PC photogrammetry

To check whether small and full JPEGs in an existing capture agree on the image
grid, start by counting exact sensor timestamp matches. The streams use
different capture gates, so a recording can have few or no pairs.

```text
python tools/photo_grid_audit.py scan.s25raw --count-only
python -m pip install opencv-python-headless
python tools/photo_grid_audit.py scan.s25raw > photo-grid.json
```

The audit compares the full JPEG resized to 512×384 against the original,
uncropped small JPEG. It reports residuals from the nominal resize and an
affine fit using widely spread matches, all in small-image pixels. Look for
a repeatable shift, scale or shear across well-covered pairs rather than a
low fitted error on one frame. The small-photo source (CPU or GPU fallback)
is not stored; repeated borders and areas without matches remain untested.
This compares two RGB rasters, not absolute focal length, pose, or depth.
It does not modify the scan or any reconstruction settings.


Use a **new, nonexistent output directory** for each reconstruction. COLMAP can skip
existing depth maps, and numbered photo filenames are reused across scans.

The dense stage keeps both sets of depth maps and writes `patch_match.log` and
`fused.fusion.log` under the COLMAP work directory. For an existing run, inspect coverage
and compare with a CPU-only refusion, without changing the original cloud:

```text
python tools/dense_stereo.py out/colmap/dense
python tools/dense_stereo.py out/colmap/dense --colmap PATH_TO_COLMAP --output support2.ply --min-support 2
```

- Missing or nearly empty **photometric** maps: check the PatchMatch log and source
  view overlap. Even full coverage here can include wrong depths; the initial estimates
  are not geometrically verified.
- Many photometric samples but few **geometric** samples: check consistency between views,
  including calibration, motion blur and overlapping views of the object.
- Good geometric coverage but few fused points: compare 3-view and 2-view support on the
  same maps. Counts describe the whole scene, not the subject. Inspect the actual
  object in the clouds; more points may be background or noise. For a second comparison, change one tolerance at a time, e.g.
  `--max-depth-error 0.02` (COLMAP default: 0.01).

To see **where** matching failed on the object, put black/white PNG masks in a
separate directory. Each mask must match its undistorted image in
`out/colmap/dense/images/` pixel for pixel. Append `.png` to the full image name
(for example, use `f0000.jpg.png` for `f0000.jpg`).

```text
python tools/dense_stereo.py out/colmap/dense --object-masks masks --object-report coverage.json --object-overlays coverage-preview
```

Cyan means the object pixel has a finite positive depth; orange means it does not.
Background pixels stay unchanged. Photometric and geometric maps get separate PNGs.
A missing map has no PNG and appears as null in the report. The colors show
coverage, not whether the depth is correct. Use new paths for the report and overlays.

If the object has weak texture, try a fresh run with `--stereo-profile weak-texture`.
This uses a larger matching window without disabling geometric checks; it can blur thin
detail. If the sparse tracks mostly lie on the background and you know the subject's
distance, `--depth-range NEAR_M FAR_M` overrides COLMAP's inferred search range.
Use camera-axis depths that cover the subject from **all** selected views. Both options
work with `pipeline.py` and `photogrammetry.py`. Keep the original run for comparison.

For a fresh capture, use diffuse light and stop at each viewpoint until a full-resolution
photo is recorded. Keep the object large in frame and take overlapping views at two heights.
A matte, textured support helps pose estimation but does not create detail on a smooth
black object.

### Trimming a photogrammetry mesh without reconstructing it

The PC pipeline keeps Poisson mesh components with at least three distinct fused
points within 1 cm. This is based on stereo observations, not triangle count:
a coarse detail can survive while a dense Poisson island supported by only one
sample is discarded. The trim cannot recover a surface missing from the cloud.

Run just this step on existing outputs (no CUDA required):

```text
python tools/object_mesh.py out/colmap/poisson.ply out/colmap/fused.ply object-retrimmed.ply
```

Use `--distance` (metres) and `--min-samples` to compare different thresholds
into separate files. The original Poisson mesh and fused cloud are not changed.
