#!/bin/bash
# rejeu.sh <orbite.exe> <dossier de sortie> : répare chaque modèle des trois listes et range
# le résultat et son journal dans <dossier>/modeles, <dossier>/hasard et <dossier>/boites.
S="$(cd "$(dirname "$0")" && pwd)"
export ORBITE_TEMPS=1
for list in modeles hasard boites; do
  [ -f "$S/$list.txt" ] || continue
  OUT="$2/$list"; mkdir -p "$OUT"; n=0
  while IFS= read -r f; do
    f=${f%$'\r'}; case "$f" in ""|"#"*) continue ;; esac
    n=$((n+1)); id=$(printf '%02d' $n)
    start=$(date +%s)
    "$1" --repair-all "$f" "$OUT/$id.stl" --complet > "$OUT/$id.log" 2>&1
    echo "fini $id code $? en $(( $(date +%s) - start )) s" >> "$OUT/etat.txt"
  done < "$S/$list.txt"
  echo TOUT >> "$OUT/etat.txt"
done
