#!/bin/bash
# sum.sh REFTAG TAG...: summed cycles over the 8 frames per set, delta vs REFTAG, max frame, match line
R=${G:-$(pwd)/fps4work}/res
ref=$1; shift
for t in "$@"; do for s in snow race; do
  f=$R/$t.$s.txt; c=$(awk '/^frame/{s+=$4; if($4>m)m=$4} END{print s, m}' $f); r=$(awk '/^frame/{s+=$4} END{print s}' $R/$ref.$s.txt)
  m=$(grep -o '[0-9] match the model[^(]*([0-9]* triangles), [0-9]* with' $f)
  echo "$t $s sum,max $c  vs $ref $(awk -v a=${c%% *} -v b=$r 'BEGIN{printf "%+.2f%%", (a-b)*100/b}')  | $m"
done; done
