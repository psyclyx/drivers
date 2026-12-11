#!/usr/bin/env bash
# compare.sh BEFORE.tsv AFTER.tsv : key before after delta (in before's key order, then after-only keys)
awk -F'\t' 'NR==FNR { b[$1]=$2; order[++n]=$1; next } { a[$1]=$2; if (!($1 in b)) { order[++n]=$1; b[$1]="-" } }
END { for (i=1;i<=n;i++) { k=order[i]; av=(k in a)?a[k]:"-"; bv=b[k];
  d=(bv ~ /^-?[0-9]+$/ && av ~ /^-?[0-9]+$/) ? sprintf("%+d", av-bv) : "";
  printf "%s\t%s\t%s\t%s\n", k, bv, av, d } }' "$1" "$2"
