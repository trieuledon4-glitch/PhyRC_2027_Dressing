#!/usr/bin/env bash
# DIEM LUU THEO GIAI DOAN (chi dung khi phat trien - bai nop van chay tu dau).
# Cach dung (chay trong tmux d, moi luc chi 1 sim):
#   Tao diem luu (chay tu dau, json phai co "luu_moc": true):
#       ./chay_tu_moc.sh SEED tu_dau SO_GIAY [JSON] [BAN]
#       vd: ./chay_tu_moc.sh 42 tu_dau 330 participant/gd2_moc.json 1
#   Chay tiep tu 1 moc:
#       ./chay_tu_moc.sh SEED TEN_MOC SO_GIAY [JSON]
#       vd: ./chay_tu_moc.sh 42 moc_xoay_xong 60
# Moc: moc_truoc_ban, moc_gap_xong, moc_xoay_xong, moc_mo_khe_xong, moc_den_nguoi, moc_lui_de, moc_tay_vao_khe, moc_b4_30, moc_b4_51  -> output/states_toi/seed<SEED>/
# JSON mac dinh = json da dung luc luu moc (ghi trong <moc>.json). Doi JSON/policy.py de thu thay doi ma khong chay lai tu dau
# (luu y: tham so doi giua chung chi co tac dung tu luc nap).
# Ket qua: log output/moc/<SEED>_<moc>_<gio>.txt, anh/video output/anh/lan_<ngay_gio>/video/xem_video.html
set -e
cd "$(dirname "$0")"
SEED=${1:?can SEED}
MOC=${2:?can TEN_MOC hoac tu_dau}
GIAY=${3:?can SO_GIAY}
JSON=${4:-}
BAN=${5:-}
DIR=output/states_toi/seed${SEED}
if [[ "$MOC" == tu_dau ]]; then
    JSON=${JSON:-participant/gd2_moc.json}
    TU=""
else
    [[ -f "$DIR/slot_${MOC}.npz" ]] || { echo "khong co $DIR/slot_${MOC}.npz - chay tu_dau truoc"; ls "$DIR" 2>/dev/null; exit 1; }
    if [[ -z "$JSON" ]]; then
        JSON=$(python3 -c "import json;print(json.load(open('$DIR/${MOC}.json'))['checkpoint'].replace('/project/',''))")
    fi
    TU="--tu-moc $MOC"
    # LUU_VAO=<ten thu muc con>: van luu moc moi (vd moc_mo_khe_xong) vao output/states_toi/seed<SEED>/<LUU_VAO>/
    [[ -n "${LUU_VAO:-}" ]] && TU="$TU --luu-moi /output/states_toi/seed${SEED}/${LUU_VAO}"
    # KIEM_TAY=1: moi lan luu (moc hoac chi hat ao) kiem tay + mep gau bang cong_cu/kiem_tay_khe.py, dung B4 khi gau CA 2 tay
    # cach vai < 8 cm hoac 1 tay ra khoi khe 2 lan lien (can output/states_toi/seed<SEED>/tay_nguoi.json)
    [[ -n "${KIEM_TAY:-}" ]] && TU="$TU --tay-json /output/states_toi/seed${SEED}/tay_nguoi.json"
    # DUNG_CUA=1: (cung KIEM_TAY) chi dung khi CA 2 ban tay da ra khoi cua tay ao
    [[ -n "${DUNG_CUA:-}" ]] && TU="$TU --dung-cua"
fi
if [[ -n "$BAN" ]]; then
    case "$BAN" in 1) export STRETCH4_GARMENT_SPAWN_SEED=2;; 2) export STRETCH4_GARMENT_SPAWN_SEED=4;;
                   3) export STRETCH4_GARMENT_SPAWN_SEED=11;; 4) export STRETCH4_GARMENT_SPAWN_SEED=1;;
                   *) echo "BAN phai la 1..4"; exit 1;; esac
fi
GIO=$(date +%m%d_%H%M)
mkdir -p output/moc "$DIR"
LOG=output/moc/s${SEED}_${MOC}_${GIO}.txt
echo "chay: seed=$SEED moc=$MOC giay=$GIAY json=$JSON -> $LOG"
BD=$(date +%s)
./run.sh python /project/chay_moc.py --policy /project/participant/policy.py --checkpoint "/project/$JSON" \
    --seed "$SEED" --seconds "$GIAY" --luu-dir "/output/states_toi/seed${SEED}" $TU \
    --output "/output/evaluation/moc_s${SEED}_${MOC}_${GIO}" > "$LOG" 2>&1 || echo "LOI - xem $LOG"
echo "xong sau $(( $(date +%s) - BD )) s thuc: $LOG"
grep -h "\[MOC\]\|Teleop.*\(grabbed\|released\|NOT loaded\)" "$LOG" | head -20 || true
