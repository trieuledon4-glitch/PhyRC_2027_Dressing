#!/usr/bin/env bash
# 21/11: chay tu moc CO MA SAT 0.35 trong output/states_toi/seed43/ms035/ (luu moc moi vao cung thu muc).
# ./participant/chay_ms035.sh TEN_MOC SO_GIAY JSON [NHAN]
cd "$(dirname "$0")/.."
MOC=${1:?}; GIAY=${2:?}; JSON=${3:?}; NHAN=${4:-$(basename "$JSON" .json)}; SEED=${SEED:-43}; DIRM=${DIRM:-/output/states_toi/seed${SEED}/ms035}
export STRETCH4_HUMAN_CONTACT_FRICTION=0.35
GIO=$(date +%m%d_%H%M)
LOG=output/moc/ms035_s${SEED}_${MOC}_${NHAN}_${GIO}.txt
echo "chay ms035 moc=$MOC giay=$GIAY json=$JSON -> $LOG"
./run.sh python /project/chay_moc.py --policy /project/${POLICY:-participant/policy.py} --checkpoint "/project/$JSON" \
    --seed "$SEED" --seconds "$GIAY" --luu-dir "${TUDIR:-$DIRM}" --tu-moc "$MOC" \
    --luu-moi "$DIRM" \
    --output "/output/evaluation/ms035_${MOC}_${NHAN}_${GIO}" > "$LOG" 2>&1 || echo "LOI - xem $LOG"
echo "xong: $LOG"
