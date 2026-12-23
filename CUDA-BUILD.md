# DriveStudy3D 0.9.0 — CUDA

## SDK
В среде разработки восстановлен распакованный Linux SDK из ранее сохранённых пакетов проекта PhotoClean, без системной установки. Обе целевые архитектуры повторно скомпилированы в 0.8.3.
NVCC 13.1.115, CUDA Runtime 13.1. В исходный архив не включены пакеты NVIDIA, библиотеки, драйверы, файлы PhotoClean и двоичные файлы. На другом компьютере используйте установленный CUDA Toolkit соответствующей ОС; Linux-пакеты .deb не подходят для Windows.

## Сборка (CMake, Qt Creator)
CPU-only (работает и без Toolkit):
```sh
cmake -S . -B build-cpu -DENABLE_CUDA=OFF -DBUILD_GUI=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-cpu --config Release
ctest --test-dir build-cpu -C Release --output-on-failure
```
CUDA (путь к Qt задаётся при необходимости):
```sh
cmake -S . -B build-cuda -DENABLE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES="75;86" -DBUILD_GUI=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-cuda --config Release
ctest --test-dir build-cuda -C Release --output-on-failure
```
Для графического симулятора используйте `-DBUILD_GUI=ON` и Qt 6.11. Для CUDA на Windows предпочтителен совместимый комплект MSVC с nvcc, а не MinGW. На Linux задайте `-DCMAKE_CUDA_COMPILER=/path/to/cuda/bin/nvcc`, при необходимости `-DCUDAToolkit_ROOT=/path/to/cuda`. Смену компилятора лучше делать в новом каталоге сборки. Отсутствие компилятора CUDA приводит к сообщению в CMake и сборке CPU; если установленный компилятор обнаружен, но Toolkit повреждён или несовместим, настройка может потребовать исправления SDK либо явного ENABLE_CUDA=OFF.

## Режимы
Linux: `DRIVESTUDY_BACKEND=cuda ./DriveStudy3D`.
Windows PowerShell:
```powershell
$env:DRIVESTUDY_BACKEND = "cuda"
.\Release\DriveStudy3D.exe
```
Путь к исполняемому файлу зависит от генератора. Вернуть auto: присвоить переменной значение "auto". Режим cuda нужен для проверки GPU, но не рекомендуется по умолчанию при единичных проверках. CUDA выполняется синхронно, результат возвращается до применения физического шага. При ошибке используется CPU; диагностическое сообщение доступно через Backend::diagnostic() и в консольном тесте.

## Сравнение и настройка
Запустите `batch_tests` — он сравнивает CPU и принудительный CUDA, в том числе 262145 запросов (два CUDA-чанка при реальном выполнении GPU). Строка **GPU EXECUTED** подтверждает фактическое исполнение, **GPU SKIPPED** означает, что проверена только CPU-ветка/резерв.

`cuda_benchmark` выводит CSV для 32, 128, 256, 512, 1024, 2048, 4096, 16384, 65536, 262144 и 524288 запросов: медиана и p95 из 31 выборки после прогрева, среднее по 1/4/16 повторениям в выборке (в зависимости от размера). Время CUDA включает H2D, ядро и D2H; значения сверяются с CPU. При отсутствии GPU столбцы CUDA пустые, причина выводится в stderr. Опция `--cpu-only` отключает CUDA; `--require-gpu` возвращает код 2, если GPU недоступна или произошла ошибка CUDA (арифметическое несовпадение — код 1).

На Windows в каталоге с exe:
```powershell
.\cuda_benchmark.exe --require-gpu > cuda-benchmark.csv
.\traffic_benchmark.exe
```
Передайте CSV и сообщения консоли для подбора порога. Имя GPU печатается при успешном запуске. Предложение порога выводится только при преимуществе ≥15% по медиане и p95 на двух соседних размерах; это эвристика, не автоматическое изменение настроек.

```powershell
$env:DRIVESTUDY_BACKEND = "auto"
$env:DRIVESTUDY_CUDA_THRESHOLD = "4096"  # пример, не измеренная рекомендация
.\DriveStudy3D.exe
```
Порог принимает целые от 1 до 1048576, по умолчанию 512. Значения cpu/cuda игнорируют порог. Для большого пакета CUDA переиспользует буфер максимум для 262144 запросов, поэтому выделение памяти не растёт с произвольным размером пакета. При ошибке любой части весь пакет пересчитывается на CPU. Небольшому городу обычно выгоднее CPU, не принудительная CUDA.

`traffic_benchmark` — 7 запусков по 21600 шагов, игрок стоит 150 секунд симуляционного времени, затем 30 секунд нажимает газ. Печатает медиану, минимум, максимум микросекунд на шаг и контрольную сумму конечных координат. Это не измерение FPS.

## Проверка SDK напрямую (Linux, без CMake)
```sh
CUDA=/path/to/cuda-13.1
g++ -std=c++20 -O2 -ffp-contract=off -DDRIVE_HAS_CUDA=1 -Isrc -c src/collision_batch.cpp -o batch.o
"$CUDA/bin/nvcc" -std=c++20 --fmad=false -gencode arch=compute_75,code=sm_75 -gencode arch=compute_86,code=sm_86 -c src/collision_cuda.cu -o cuda.o
g++ -std=c++20 -O2 -ffp-contract=off -Isrc tests/batch_test.cpp batch.o cuda.o "$CUDA/lib64/libcudart_static.a" -lrt -ldl -pthread -o batch_tests
./batch_tests
```
Данный вариант реально собран и запущен в среде разработки, но вызов cudaGetDeviceCount вернул ошибку драйвера. Дополнительно сгенерированы отдельные cubin для sm_75 и sm_86. Проверки CUDA-ядра с физической GPU и сборки Qt/CMake ещё предстоят.

В версии 0.8.3 CUDA-ядро не изменялось; заново скомпилировано для sm_75 и sm_86. Приоритетные участники проверены через CPU и резервный путь CUDA. BENCHMARK-CPU.csv и BENCHMARK-TRAFFIC.txt — исторические замеры 0.8.1.


## 0.9.0: аппаратная проверка

CUDA-исходники не изменились относительно 0.8.3. SDK PhotoClean в текущем временном окружении не восстановлен повторно; результат компиляции sm_75/sm_86 относится к 0.8.3. Для локальной новой сборки используйте REQUIRE_CUDA=ON, чтобы отсутствие nvcc не привело к незаметному отключению CUDA. Например, Windows PowerShell:

```powershell
.\scripts\build-windows.ps1 -QtRoot C:\Qt\6.11.2\msvc2022_64 -Mode cuda
nvidia-smi -L
.\scripts\benchmark-gpu.ps1 -GpuIndex 0
```

Если обе карты стоят в одном ПК, повторите для индекса второй карты из nvidia-smi. Скрипт выбирает UUID через CUDA_VISIBLE_DEVICES, сохраняет модель, драйвер и объём памяти, проверяет batch_tests и обязательное выполнение GPU (--require-gpu); отсутствие реальной CUDA — ненулевой код. Восстанавливает CUDA_VISIBLE_DEVICES при завершении. traffic_benchmark измеряет только CPU; cuda_benchmark сравнивает GPU и CPU с передачами. Для отрисовки F11 показывает число вызовов, среднюю частоту paintGL и время CPU подачи GL-команд. Это не время GPU. Измерьте один и тот же маршрут/позицию при одинаковых настройках обзора, разрешении, VSync и состоянии зеркал. Сопоставьте F11 до/после отключения зеркал (M). Порог AUTO остаётся 512 до измерений; CUDA не ускоряет отрисовку OpenGL напрямую.
