#!/bin/zsh
set -eu
cd "${0:A:h}/../.."
app="$PWD/build/gait/Gait.app/Contents/MacOS/Gait"
if [[ ! -x "$app" || ! -x build/gait/gait-cli ]]; then
    cmake -S coursework/gait -B build/gait -DCMAKE_BUILD_TYPE=Release
    cmake --build build/gait --parallel 5
fi
export GAIT_SESSION_ROOT="$PWD/ReportWriting/local_trials"
mkdir -p "$GAIT_SESSION_ROOT"
print 'Подключите D455f к USB 3. Закройте другие программы, использующие камеру.'
print 'Для доступа к камере введите пароль macOS. При вводе символы скрыты.'
sudo -v
if [[ "${1:-}" == "--overground" ]]; then
    print 'Для прохода по полу дождитесь команды «Идите».'
    exec "$app" --lab
fi
print 'Тредмил. Настройте кадр, нажмите «Остановить» и один раз снимите пустое полотно.'
print 'Нажмите «Записать ходьбу». Через 20 секунд начнётся запись. Сохраняйте ровный шаг.'
exec "$app" --treadmill
