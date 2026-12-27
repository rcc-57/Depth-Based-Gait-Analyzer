#!/bin/zsh
set -eu
cd "${0:A:h}/../.."
if [[ "$#" -gt 1 || ( "$#" -eq 1 && "$1" != "--check" ) ]]; then
    print 'Для проверки без камеры укажите --check. Для запуска с камерой не указывайте параметров.'
    exit 2
fi
print 'Проверка сборки и модели позы перед съёмкой…'
cmake -S coursework/gait -B build/gait -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/gait --parallel 5
failed=0
ctest --test-dir build/gait --output-on-failure || failed=1
export MPLCONFIGDIR="$PWD/build/gait/matplotlib"
mkdir -p "$MPLCONFIGDIR"
if ! build/gait-deps/venv/bin/python coursework/gait/pose_worker.py \
    build/gait-deps/pose_landmarker_lite.task </dev/null >/dev/null; then
    print 'Не удалось запустить модель позы. Сохраните сообщение об ошибке. Проход пока не снимайте.'
    failed=1
fi
if (( failed )); then
    print 'Проверка не завершена. Скопируйте вывод Terminal. Камера не запускалась.'
    exit 1
fi
if [[ "${1:-}" == "--check" ]]; then
    print 'Проверки пройдены. Камера не запускалась.'
    exit 0
fi
print 'Проверки пройдены. Пустой пол и пробный проход будут записаны отдельно.'
exec coursework/gait/lab.command --overground
