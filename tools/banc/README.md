# Banc d'essai de la réparation

Jusqu'à trois listes de vos propres modèles (`modeles.txt`, `hasard.txt`, `boites.txt`, un chemin par
ligne, `#` pour un commentaire ; voir `modeles.exemple.txt`), à rejouer avant et après un changement
du moteur de réparation. Ces listes ne sont pas versionnées.

    bash tools/banc/rejeu.sh <orbite.exe d'avant> <dossier>/avant
    bash tools/banc/rejeu.sh <orbite.exe d'après> <dossier>/apres
    python tools/banc/bilan.py <dossier>/avant <dossier>/apres

`bilan.py` donne pour chaque modèle le verdict, le temps, le nombre de faces et dit si la sortie est
identique au bit près ; sinon l'écart entre les deux sorties (`ecart.py`, avec numpy et scipy).
Compter environ 45 minutes par rejeu. Les temps ne se comparent que mesurés le même jour.
