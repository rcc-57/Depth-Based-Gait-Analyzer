# Прототип «Оценка походки»

Отдельная сборка для macOS arm64. Использует уже собранный librealsense 2.59.1 с RSUSB и ROS2. Видео и результаты обработки хранятся локально. Команды запускаются из корня репозитория.

```sh
python3 -m venv build/gait-deps/venv
build/gait-deps/venv/bin/python -m pip install -r coursework/gait/requirements.txt
curl -fSsL https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task \
  -o build/gait-deps/pose_landmarker_lite.task
shasum -a 256 build/gait-deps/pose_landmarker_lite.task
cmake -S coursework/gait -B build/gait -DCMAKE_BUILD_TYPE=Release
cmake --build build/gait --parallel 6
ctest --test-dir build/gait --output-on-failure
open build/gait/Gait.app
```

Версии зависимостей проверены с Python 3.14 arm64. SHA-256 тестовой модели — `59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a`. Модуль позы и модель локальные. Подготовка окружения загружает зависимости и веса без передачи записей.

## Файловая обработка

В GUI откройте `.db3` и нажмите **Обработать**. Просмотр кадров и график траекторий доступны и без калибровки пола. Папка результатов по умолчанию — `~/Library/Application Support/GaitCoursework/Sessions`. При необходимости её можно задать переменной `GAIT_SESSION_ROOT`. Каждая обработка создаёт отдельную папку.

```sh
input=ReportWriting/local_trials/d455f.2u6kaN/gait.db3
out=ReportWriting/local_trials/P001-analysis
build/gait/gait-cli analyze "$input" "$out" --participant P001
open -n -a "$PWD/build/gait/Gait.app" --args --show-result "$PWD/$out/result.json"
```

Для калибровки используйте запись с камеры в положении, в котором будет проводиться проба. Отметьте три хорошо различимые точки ровного пола. Первая задаёт начало, вторая лежит в направлении прохода, третья находится сбоку. Аргументы команды `floor` после времени — координаты этих точек в пикселях исходного RGB, считая от левого верхнего угла. Время в секундах отсчитывается от самой ранней глобальной метки кадра. Размер выводимого JPEG может отличаться от исходного кадра.

```text
gait-cli floor INPUT NEW_FLOOR_FILE TIME_S U0 V0 U1 V1 U2 V2
gait-cli analyze INPUT NEW_OUTPUT --participant P001 --start START_S --end END_S --floor FLOOR_FILE
```

В GUI укажите границы прямолинейного прохода и выберите файл пола. Для сравнения с ручной разметкой добавьте `--manual FILE` или выберите CSV в GUI. Первая строка CSV — `side,color_number`, далее `L` или `R` и номер RGB-кадра из `frames.csv`, по возрастанию. Разметку делают по исходным кадрам до просмотра автоматических событий.

## Камера

**Проверить камеру** запускает предпросмотр без записи `.db3`. **Начать запись** и **Остановить** управляют отдельным процессом захвата. Если macOS не даёт ему открыть USB-устройство, выполните захват из Terminal. Повышенные права требуются только процессу захвата и передаче прав на созданный файл.

```sh
mkdir -p ReportWriting/local_trials
session="ReportWriting/local_trials/$(uuidgen)"
sudo build/gait/gait-cli record "$session" P001 10
sudo chown -R "$(id -u):$(id -g)" "$session"
build/gait/gait-cli inspect "$session/recording.db3" "$session/inspection"
```

Открывайте `recording.db3` после успешного завершения. Если запись прервалась, проверьте журнал и `session.json`. Незавершённый захват сохраняется с именем `recording.partial.db3`.

В основе детектора контактов лежат геометрические признаки опоры, которые предстоит сверить с покадровой разметкой. Измеренные показатели и протокол проверки приведены в локальном отчёте `ReportWriting/camera_and_gait_status.md`.
