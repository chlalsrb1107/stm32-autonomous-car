#!/bin/bash
# Board -> Gerber/drill -> fabrication package (+ independent check). Board can stay open in Allegro (works on a snapshot copy).
set -e
P=C:/ebs/09_CarBoard/pcb; C=$P/cam; F=$P/fabrication; B=C:/Cadence/SPB_22.1/tools/bin
cp $P/board/car_board_net.brd $C/car_snapshot.brd
cd $C && $B/artwork.exe ./car_snapshot.brd > artwork.out 2>&1 || true
cd $C && $B/nctape.exe -n CAR_BOARD.drl ./car_snapshot.brd > nctape.out 2>&1
for p in "F_Cu gtl" "B_Cu gbl" "F_Mask gts" "B_Mask gbs" "F_Silk gto" "F_Paste gtp" "Edge_Cuts gko"; do set -- $p; cp $C/$1.art $F/CAR-$1.$2; done
printf 'G04 empty layer*\n%%FSLAX35Y35*%%\n%%MOMM*%%\nM02*\n' > $F/CAR-B_Silk.gbo; cp $F/CAR-B_Silk.gbo $F/CAR-B_Paste.gbp
sed -e 's/^METRIC$/METRIC,LZ\n;FILE_FORMAT=3:5/' $C/CAR_BOARD-1-2.drl > $F/CAR-PTH.drl
sed -e 's/^METRIC$/METRIC,LZ\n;FILE_FORMAT=3:5/' $C/CAR_BOARD-1-2-np.drl > $F/CAR-NPTH.drl
cd $P/scripts && node addslots.js $F/CAR-PTH.drl pins.txt
cd $P/scripts && node --max-old-space-size=6000 gcheck_car.js $F car_check.ppm > car_check.json 2>car_check.err
echo cam-done
