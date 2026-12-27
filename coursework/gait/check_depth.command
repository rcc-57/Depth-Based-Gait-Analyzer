#!/bin/zsh
# Static reference sequence for one unchanged camera setup. No settings are written to the device.
set -eu
umask 077
cd "${0:A:h}/../.."
cli="$PWD/build/gait/gait-cli"
root="$PWD/ReportWriting/local_trials"
[[ -x "$cli" ]] || { print 'Сначала соберите gait-cli.'; exit 1; }
if (( $# > 1 )) || [[ $# == 1 && "$1" != --check && "$1" != --verify ]]; then
    print 'Параметры --check для проверки без камеры, --verify для контрольной серии.'
    exit 2
fi
mode="${1:-calibrate}"
print 'Закройте приложение съёмки. Не двигайте камеру и стол. Сохраняйте одинаковое освещение.'
if [[ "$mode" == --verify ]]; then
    print 'Проверка поправки • три записи по 4 секунды, без ходьбы.'
    print 'От центра B к A отложите 55 см (P) и 165 см (Q). Сделайте две маленькие метки. Оставьте A, B, M и C.'
    print 'Измерьте от центра B до центра боковой метки C. После ввода расстояния уберите рулетку.'
else
    print 'Контроль глубины • четыре записи по 4 секунды, без ходьбы.'
    print 'Положите рулетку вдоль B → A. Ноль на центре B. Считайте положения средней метки и A от этого же нуля.'
fi
print 'Перед записью уберите рулетку. Коробку ставьте лицом к камере, одинаково во всех положениях.'
print 'Середину нижнего ребра передней стенки совмещайте с центром метки. Боковые стенки параллельны линии B → A.'
if [[ "${1:-}" == --check ]]; then
    print 'Сценарий доступен. Камера не запускалась.'
    exit 0
fi
function read_mark_cm() {
    local mark="$1" raw
    while true; do
        read -r "raw?Расстояние от B до $mark в см, без единиц (q — выход) > " || exit 1
        [[ "$raw" != q ]] || exit 0
        raw=${raw//,/.}
        if [[ "$raw" =~ '^[0-9]{1,3}([.][0-9]{1,2})?$' ]] && (( raw > 0 && raw < 700 )); then
            REPLY="$raw"
            return
        fi
        print 'Введите положительное число сантиметров.'
    done
}
mkdir -p "$root"
if [[ "$mode" == --verify ]]; then
    read_mark_cm 'боковой метки C'
    out=$(mktemp -d "$root/depth-verify.XXXXXX")
    printf 'mark,from_B_cm\nB,0\nP,55\nQ,165\nC,%s\n' "$REPLY" > "$out/reference.csv"
    names=(floor P Q)
    hints=('Пустой пол со всеми метками, без коробки и рулетки.' 'Коробка на P, 55 см от B к A.' 'Коробка на Q, 165 см от B к A.')
else
    read_mark_cm 'средней метки'
    mid="$REPLY"
    read_mark_cm 'A'
    far="$REPLY"
    (( far > mid )) || { print 'Проверьте порядок меток. A дальше средней.'; exit 1; }
    out=$(mktemp -d "$root/depth-check.XXXXXX")
    printf 'mark,from_B_cm\nB,0\nM,%s\nA,%s\n' "$mid" "$far" > "$out/reference.csv"
    names=(floor B M A)
    hints=('Пустой пол. Уберите рулетку и коробку, оставьте все метки.' 'Коробка на ближней метке B.' 'Коробка на средней метке.' 'Коробка на дальней метке A.')
fi
print "Папка проверки $out"
for ((i=1; i<=${#names}; i++)); do
    tag="$names[$i]"
    print "\n$i из ${#names}. $hints[$i] Выйдите из кадра."
    read -r 'answer?Enter — записать, q — завершить > ' || exit 1
    [[ "$answer" != q ]] || exit 0
    sudo -v
    print 'Записываю. Дождитесь сообщения о сохранении.'
    if ! sudo -n "$cli" record "$out/$tag" DEPTHCHECK 4 --guided > "$out/$tag.log" 2>&1; then
        tail -10 "$out/$tag.log"
        print "Не удалось записать $tag. Предыдущие записи сохранены."
        exit 1
    fi
    [[ -s "$out/$tag/recording.db3" ]] || { print "Не найден файл $tag."; exit 1; }
    print "Запись $tag сохранена."
done
print 'Готово. Все записи сохранены. Камеру оставьте на месте.'
