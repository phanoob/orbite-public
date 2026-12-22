# Orbite

Visualiseur 3D rapide et élégant, écrit en Rust, avec rendu accéléré par la carte graphique (wgpu : DirectX 12, Vulkan ou Metal).

Ouvrez un modèle, tournez autour, et convertissez-le dans un autre format en deux clics.

## Formats

| Format | Ouvrir | Enregistrer | Remarques |
|---|---|---|---|
| STL (binaire et texte) | ✔ | ✔ | sommets fusionnés à l'ouverture |
| 3MF | ✔ | ✔ | composants, transformations, couleurs de base, unités |
| OBJ | ✔ | ✔ | couleurs, textures (.mtl + images) |
| GLB / glTF | ✔ | ✔ (GLB) | nœuds, couleurs, textures (PNG, JPEG, WebP) |
| FBX (binaire et texte) | ✔ | ✔ (binaire 7.4) | maillage statique, normales, couleurs, UV et textures intégrées ; quads conservés à l'export |
| USD (.usd, .usda, .usdc, .usdz) | ✔ | ✔ (USDZ) | transformations, matériaux UsdPreviewSurface, textures ; l'USDZ s'ouvre sur iPhone/iPad en réalité augmentée |
| PLY (binaire et texte) | ✔ | ✔ | couleurs de sommets (textures converties en couleurs) |
| OFF | ✔ | ✔ | |
| STEP (.step, .stp) | ✔ | | pièces et assemblages en millimètres, couleurs ; découpés en triangles à l'ouverture. Lecteur de [SolidCraft](https://github.com/tangency-labs/solidcraft) (MIT ou Apache-2.0) |

L'axe vertical et les unités sont convertis automatiquement : Z en millimètres pour STL et 3MF, Y pour OBJ, Y en mètres pour GLB ; à l'ouverture de FBX et USD, les réglages du fichier sont respectés. L'export FBX utilise Y vers le haut et déclare ses unités en millimètres.

Les textures (PNG, JPEG, WebP) sont affichées et conservées à l'export en GLB, OBJ, FBX et USDZ. Le FBX contient ses images dans le même fichier (WebP réencodé en PNG pour la compatibilité). Cet export porte sur le maillage affiché, sans animation ni squelette. Le STL, le 3MF et l'OFF ne gardent que la forme ; le PLY garde les couleurs (textures converties en couleurs de sommets).

## Utilisation

- **Ouvrir** : bouton *Ouvrir*, Ctrl+O, glisser-déposer un fichier dans la fenêtre, ou `orbite.exe modele.stl` (pratique avec « Ouvrir avec… »).
- **Naviguer** : clic gauche pour orbiter, clic droit ou molette enfoncée pour déplacer, molette pour zoomer, double-clic ou F pour recadrer.
- **Vues** : 1 face, 2 dessus, 3 droite, 4 gauche, 5 arrière, 6 dessous, 0 iso.
- **Affichage** : W arêtes, G grille, O orthographique, L lisse/facettes, I fiche d'informations, R rendu réaliste. Les menus *Affichage* et *Vue* de la barre du haut regroupent ces options.
- **Panneau Outils** (bouton ⚙) : sept onglets — *Modèle* (inspection, morceaux, contrôle pour l'impression 3D, orientation), *Retouche* (dimensions, mesure à taille cible, simplification, remaillage et reconstruction globale de secours), *Apparence*, *Lithophanie*, *Laser* (fichiers pour graveuse laser), *Découpe* (couper en deux avec tenons) et *Aide*.
- **Exporter** : menu *Exporter*, puis Ctrl+S pour réutiliser le dernier format. L'option *Export express* enregistre directement à côté du fichier d'origine, sans fenêtre.

### Retoucher le modèle

- **Redimensionner** : saisir la largeur, la profondeur ou la hauteur en mm (proportions verrouillables), ou une échelle en %. Raccourcis ×½, ×2 et conversion pouces ↔ mm.
- **Mesurer et redimensionner à une longueur cible** : bouton *Mesurer* de la barre du haut, ou *Retouche › Mesure et taille cible*. Cliquer les points A et B sur la pièce ; l'accrochage aux sommets est activé par défaut et peut être décoché pour choisir des points sur les faces. Le segment et sa longueur sont affichés dans la vue. Saisir la **Longueur cible**, puis cliquer **Redimensionner à cette mesure** : une mesure de 2 mm avec une cible de 3 mm applique ×1,5 aux trois axes du modèle entier, même si certains morceaux sont masqués. Les proportions restent donc conservées, indépendamment du verrou des dimensions. La mesure suit le redimensionnement et affiche la nouvelle longueur. Un troisième clic recommence une mesure ; Ctrl+Z annule la retouche.
- **Simplifier** : réduit le nombre de triangles en gardant la forme (meshopt).
- **Remailler en quads** : refait un maillage régulier de quadrilatères, à la manière de Quad Remesher (algorithme Instant Meshes). On choisit le nombre de faces visé ; l'option *Garder les arêtes vives* aligne le maillage sur les arêtes franches (angle réglable). Un avertissement s'affiche si des parties fines ont disparu.
- **Évider pour la résine** : *Retouche › Évider pour la résine*. Creuse l'intérieur en gardant une **paroi** d'épaisseur choisie (0,8 à 5 mm, 2 mm par défaut) sous la surface, qui ne bouge pas, et perce des **trous de drainage** pour que la résine s'écoule (nombre et diamètre réglables, 2 trous de 3 mm par défaut). Les trous vont aux points bas de chaque creux, côté plateau selon l'axe vertical du fichier, et s'écartent l'un de l'autre ; *Placer les trous à la main* permet de les poser d'un clic sur la pièce (un cercle montre leur taille). Les parties trop fines (bras, doigts) restent pleines, comme les creux trop petits ; un creux qu'aucun trou n'atteint est rempli, pour ne jamais enfermer de résine. La *Finesse* (rapide, normale, fine) règle la grille du calcul. Le message de fin donne la résine avant et après, le gain et la paroi mesurée. La pièce doit être réparée avant ; le résultat passe le contrôle complet (aucun croisement) avant d'être montré.
- **Annuler** : Ctrl+Z ou ↶ (12 retouches gardées). Les retouches tournent en arrière-plan ; le résultat s'exporte comme un modèle ouvert.

### Couper en deux pour l'impression

L'onglet *Découpe* coupe une pièce trop grande pour le plateau en deux morceaux fermés, avec des tenons d'un côté et leurs trous de l'autre pour les recoller bien en place.

- **Plan de coupe** : choisir l'axe (X, Y ou Z) et la position en mm. Le plan s'affiche en transparence dans la vue, avec la section coupée en jaune. *Incliner le plan* le tourne jusqu'à ±60°. On peut aussi le régler à la souris sur le modèle : les flèches X, Y et Z le font glisser, les deux anneaux l'inclinent, sans butée : au-delà de 45°, le plan passe tout seul sur l'axe dont il est le plus proche (le panneau suit, les tenons restent du même côté) ; avec Ctrl, par pas de 1 mm ou de 5°. La flèche de l'axe de coupe déplace la coupe ; les deux autres déplacent le centre du plan, autour duquel il s'incline (sans inclinaison, cela ne change pas la coupe). *Recentrer* le remet au milieu.
- **Sections à couper** : par défaut, tout ce que le plan traverse est coupé. Pour ne couper qu'une partie, par exemple le cou pour détacher la tête sans trancher les bras au même niveau, cliquer sur sa section dans la vue : elle passe en orange, et les autres parties traversées restent entières (elles suivent le morceau auquel elles sont rattachées). Un nouveau clic la retire ; *Toutes* revient à la coupe complète. Si les deux côtés restent reliés par une section non choisie, la coupe est refusée.
- **Tenons** : ronds ou carrés, diamètre (ou côté) et hauteur en mm. Le nombre est automatique (selon la surface coupée) ou choisi, par îlot : une coupe à travers deux jambes donne un îlot par jambe, chacun avec ses tenons. Ils se placent seuls à l'intérieur de la coupe, loin des bords, là où il reste assez de matière pour le trou. Décocher *Ajouter des tenons* pour une coupe simple.
- **Jeu d'assemblage** : 0,2 mm par défaut (de 0 à 0,5 mm), ajouté de chaque côté du trou et au fond. Augmenter si les tenons forcent, diminuer s'ils flottent.
- **Tenons sur** : choisir la moitié qui porte les tenons (en général celle du bas, pour imprimer les tenons vers le haut).
- **Couper en deux** : les deux moitiés apparaissent écartées (10 mm par défaut). Chaque morceau s'exporte ensuite à part (*Exporter le morceau 1, 2…*, avec « tenons » ou « trous » selon ce qu'il porte). Ctrl+Z défait une coupe à la fois.
- **Couper encore** : recouper l'un des morceaux en gardant les autres. Le plan revient ; cliquer sur la section du morceau à recouper, puis couper. On enchaîne autant de coupes qu'il faut ; les trous des nouveaux tenons évitent ceux d'avant.
- **Refaire la coupe** : annule la dernière coupe et revient au plan avec les mêmes réglages (axe, position, inclinaison, sections choisies), pour l'ajuster.

Le modèle doit être fermé à l'endroit de la coupe : sinon, réparer d'abord. Si une paroi est trop fine pour un trou, la coupe se fait sans tenon sur cet îlot et un avertissement le signale.

### Contrôler et réparer pour l'impression 3D

L'onglet *Modèle* affiche un bilan dès qu'il est ouvert : trous, arêtes non-manifold, faces mal orientées, dégénérées ou en double, morceaux isolés, microvolumes attachés, contacts par un sommet et surfaces qui se croisent. Le bouton **Réparer** corrige ce qui peut l'être, en arrière-plan et annulable avec Ctrl+Z :

- recoud les fissures (jonctions en T) et bouche les trous, plats ou non, quelle que soit leur taille ;
- remet les faces dans le bon sens, sans toucher aux cavités ni aux volumes emboîtés ;
- retire les faces plates, les doublons, les ailettes et les cloisons internes ;
- retire les morceaux minuscules et les microvolumes fermés accrochés à la surface par une arête (moins de 0,02 % de la surface principale), sauf si **Retirer les petits morceaux** est décoché. Ces volumes sont recherchés avant de boucher les trous : leur retrait peut révéler le contour d'une ouverture auparavant incomplète.

Le bilan distingue aussi les **contacts par un sommet** : plusieurs nappes distinctes autour d'un même point, même quand chaque arête a deux faces. La présence d'un tel contact empêche le verdict « prêt à imprimer ». Les coutures de textures ne sont pas considérées comme des contacts.

#### Un seul bouton Réparer

**Réparer** suit un seul parcours, quelle que soit la cause du défaut, dans une seule retouche :

1. **Nettoyage** : trous, orientations, faces plates et doublons.
2. **Raccords refaits** si la surface n'est toujours pas fermée : le voisinage des arêtes abîmées est retiré puis rebouché, ce qui débloque l'étape suivante.
3. **Découpe locale** des croisements, puis **traitement des contacts**.
4. **Chirurgie locale** pour tout ce qui reste : les faces en défaut et leur voisinage sont retirés puis rebouchés ; seules les faces neuves sont recontrôlées et le rayon ne grandit que si un défaut revient. Elle s'arrête si plus d'un quart de la surface est concernée ou si la forme s'écarte de plus de 1 % de la diagonale.
5. **Reconstruction volumique** en dernier recours, reprojetée sur la surface d'origine, et refusée si l'écart dépasse deux pas de grille. La surface retracée sur la grille est ensuite allégée là où elle est plate (un modèle sans couleurs passe souvent de plusieurs millions de faces à quelques centaines de milliers) ; l'allègement n'est gardé que s'il n'ajoute aucun défaut, même une face écrasée, et que l'écart reste dans la limite.

Les étapes inutiles sont sautées. La case **Retirer les petits morceaux** reste respectée. Le résultat annonce l'**écart de forme** mesuré entre l'original et le modèle réparé (le pire écart courant et la pointe, en mm), car un compteur à zéro ne dit pas si le modèle ressemble encore à l'original. Ctrl+Z annule toute la réparation en une fois.

**Une amélioration partielle reste utile.** Après chaque étape, Orbite garde uniquement un résultat dont le nombre total de défauts contrôlés diminue. Les trous sont comptés par leurs arêtes ouvertes, et les petits morceaux ne comptent que si leur retrait est demandé. Le meilleur résultat est conservé même si la suite ne résout pas tout. L'avertissement indique les défauts restants et le modèle reste « à réparer » tant qu'il a des trous, contacts, croisements ou défauts de topologie. Une annulation conserve toujours le modèle initial ; Ctrl+Z annule en une fois une amélioration acceptée.

Le traitement des contacts peut subdiviser des faces et créer une séparation microscopique, de l'ordre de **0,001 % de la diagonale du modèle**. Il peut donc détacher deux pièces tangentes. Les couleurs et UV sont interpolés. Une tentative qui créerait un défaut supplémentaire est refusée et le modèle de départ est conservé.

Si le contrôle rapide est partiel, cliquer **Réparer** affiche l'avertissement du calcul complet. **Analyser complètement et réparer** lance alors le contrôle puis les corrections nécessaires. Aucune correction ne démarre avant ce choix. L'analyse complète seule reste disponible séparément.
#### Surfaces qui se croisent

La ligne **Surfaces qui se croisent** compte les paires de triangles qui se coupent ou se recouvrent à plat, dans un même morceau ou entre plusieurs morceaux. Un tel croisement empêche le verdict « prêt à imprimer ». Les bords normalement partagés, les contacts ponctuels et les doublons déjà comptés dans leur catégorie sont exclus. Cliquer sur cette ligne affiche des segments magenta à l'endroit des croisements, avec navigation et cadrage comme pour les autres défauts.

Le calcul utilise une hiérarchie de volumes englobants et des calculs en double précision. Sur les cas pathologiques, une borne de 50 millions d'opérations de recherche interrompt l'analyse : le bilan porte alors la mention **partiel**, donne une borne inférieure et ne déclare pas le modèle prêt à imprimer. Des détails sous la tolérance numérique peuvent ne pas être distingués.

Le bouton **Analyse complète…** propose alors un avertissement : le traitement peut durer plusieurs minutes et solliciter fortement le processeur et la mémoire. **Lancer l'analyse complète** retire uniquement le plafond de travail des croisements ; le contrôle rapide reste le défaut. Un compteur affiche le travail de la recherche en cours et **Annuler le calcul** conserve le bilan précédent. Les repères visuels restent plafonnés. Le mode complet est transmis aux étapes de Réparer et aux contrôles suivants du modèle courant, puis réinitialisé à l'ouverture d'un nouveau fichier. Une annulation ou un contrôle partiel ne peut pas produire le verdict « prêt à imprimer ».

La correction locale, incluse dans **Réparer**, découpe les faces sur les lignes d'intersection et recoud leurs voisins. Les portions internes au volume uni sont retirées. Les positions, couleurs, textures et UV des faces valides hors de cette zone sont conservés ; les nouveaux coins interpolent les attributs. Le parcours complet peut retourner les normales et le sens des faces pour corriger une orientation, sans déplacer leurs sommets. La commande locale isolée garde un contrôle strict du sens des faces hors zone. La découpe garde les quads non touchés ; le nettoyage topologique peut les trianguler. Les contacts sont préparés avant la découpe si nécessaire.

Une seconde passe locale peut traiter les seuls croisements résiduels, en conservant le volume de référence entre les passes. Elle est bornée à deux découpes et ne repart pas silencieusement du modèle initial après un échec. Les tentatives de raccord s'arrêtent si le maillage ne change plus. L'avancement indique l'étape, le numéro de recherche, le travail courant et le total cumulé, qui reste croissant entre les recherches. Les contrôles déjà connus du Mesh exact sont réutilisés. Des configurations ambiguës restent refusées en conservant le modèle initial. Aucun basculement automatique vers les voxels.
Dans *Retouche › Reconstruction globale (voxel, secours)*, **Reconstruire tout le volume** reste une opération différente, choisie explicitement. Elle ferme et oriente les faces puis échantillonne le volume sur une grille et reconstruit toute la surface par tétraèdres. Les parties communes de deux volumes sont réunies ; les cavités correctement orientées sont conservées. Des microvolumes parasites peuvent être retirés pour fermer une ouverture, et les fragments minuscules sont nettoyés après reconstruction.

Le **Pas de reconstruction**, en mm, contrôle le détail : plus il est petit, plus le calcul et le résultat sont lourds. Le pas initial vaut le plus grand côté divisé par 320. Le pas effectif et le nombre de points sont affichés ; le calcul borne la grille à 64 millions de points et 768 points environ par côté. Le résultat peut contenir davantage de triangles que l'original ; au-delà de deux millions de triangles, l'opération demande un pas plus grand. Les détails, fentes ou morceaux plus fins que le pas peuvent disparaître, et des morceaux tangents peuvent fusionner. Les couleurs sont transférées depuis la surface d'origine ; les textures sont converties en couleurs de sommets, sans conserver les UV, matières PBR ni quads.

Le résultat global doit passer un nouveau contrôle complet avant de remplacer le modèle : aucune ouverture, arête non-manifold, face mal orientée, face en double, contact par sommet ou intersection ne doit subsister. Un contrôle incomplet ou un échec conserve le modèle de départ. Les deux opérations sont annulables avec Ctrl+Z ; le fichier d'origine sur disque reste intact jusqu'à un export volontaire. Les traitements sont intégrés à l'exécutable ; Cargo récupère automatiquement les dépendances Rust, dont Spade pour la triangulation locale.

#### Sélectionner et gérer les morceaux

Cliquer sur **Morceaux** dans le bilan *Modèle › Impression 3D* cadre l'ensemble et colore chaque morceau avec une teinte différente, même si le modèle ne présente aucun défaut. Un deuxième clic, ou décocher **Gérer les morceaux**, restitue les matières et textures d'origine. La liste indique les morceaux, classés du plus grand au plus petit par surface.

Dans cette vue, cliquer sur un morceau dans la scène ou dans la **Liste des morceaux** le sélectionne en jaune. Le clic dans la scène choisit le premier morceau visible sous le pointeur ; un glissement garde la rotation de caméra. Tous les morceaux sont accessibles dans une liste défilante, sans limite à 64 entrées.

- **Cadrer**, ou double-cliquer sur le morceau : rapprocher la caméra de la sélection.
- **Isoler**, **Masquer/Afficher** et les cases de la liste : modifier temporairement la visibilité. **Tout afficher** rétablit l'ensemble ; au moins un morceau reste visible. F cadre les morceaux visibles quand certains sont masqués.
- **Exporter ce morceau…** : enregistrer uniquement la sélection dans l'un des formats d'export, avec ses coordonnées, couleurs et textures d'origine, sans recentrage. Le nom proposé porte le suffixe `-morceau-N`. Le menu **Exporter** de la barre du haut conserve toujours le modèle entier, même si certains morceaux sont masqués.
- **Supprimer** : retirer uniquement la sélection du modèle ; c'est une retouche annulable avec Ctrl+Z. Le dernier morceau ne peut pas être supprimé.
- **Unir au reste du modèle** : rattacher un morceau séparé, sans le pont ni le socle d'un autre logiciel.
  - **Rapprocher** l'amène au point le plus proche du reste et l'y enfonce un peu (0,3 mm au départ, réglable).
  - **Déplacer** affiche des flèches X, Y, Z dans la vue, et les valeurs en mm ; Ctrl donne un pas de 1 mm. **Remettre en place**, ou Ctrl+Z, annule le déplacement.
  - **Unir** soude le morceau là où il est, contrôle le résultat et le montre. Si les surfaces ne se touchent pas, ou si la soudure laisse le moindre défaut, Orbite le dit et ne change rien. Le modèle doit être réparé avant. Compter une à deux minutes sur un modèle de 4 millions de triangles ; le calcul peut être annulé. Seul le morceau bouge, sans rotation ni changement de taille.

La sélection, les couleurs et la visibilité fonctionnent aussi en rendu réaliste et ne changent ni le modèle, ni ses exports 3D, ni l'historique. Les morceaux sont les composantes reliées par des arêtes du bilan ; une couture de texture ne les sépare pas, tandis qu'un contact par un seul sommet ne mélange pas leurs couleurs. Un microvolume encore accroché par une arête garde la couleur de son support. Ouvrir, retoucher ou annuler une retouche du modèle réinitialise cette vue.

#### Réparer tout un dossier

*Modèle › Réparer un dossier › Choisir un dossier…* répare tous les modèles du dossier choisi (sans ses sous-dossiers), un par un, en fond : le modèle affiché reste utilisable. Chaque fichier passe par le contrôle complet puis le bouton **Réparer**. Les originaux ne sont jamais modifiés : les modèles réparés sont écrits sous le même nom dans le sous-dossier `Réparés`, au même format (STL pour un STEP, GLB pour un glTF). Aucun fichier déjà présent n'est remplacé : si le nom est pris (deux modèles de même nom, ou dossier déjà réparé une fois), le nouveau fichier est numéroté, par exemple `piece (2).stl`, et le bilan aussi. Un modèle déjà prêt à imprimer, ou qu'Orbite ne sait pas rendre imprimable, n'est pas réécrit. Le fichier `Réparés\Bilan.csv` (ouvrable dans un tableur) donne pour chaque fichier le résultat, les défauts avant et après, l'écart de forme et la durée ; « Réparé, à vérifier » signale une forme nettement changée (trous bouchés, parties retracées). **Annuler le dossier** arrête après l'étape en cours.

#### Voir les défauts sur la pièce

Dans *Modèle › Impression 3D*, cocher **Montrer les défauts**, ou cliquer sur une ligne de défauts du bilan. La ligne **Morceaux** active la gestion décrite ci-dessus ; les repères des petits morceaux restent accessibles dans le filtre des défauts. Les repères sont colorés par catégorie : bords ouverts en orange, arêtes non-manifold en rouge, faces mal orientées en rose, faces dégénérées en jaune, faces en double en violet, sommets en double en bleu, petits morceaux et microvolumes en vert, contacts par un sommet en orange corail et croisements en magenta.

Le filtre permet de choisir une catégorie. Les flèches passent au repère précédent ou suivant et le cadrent ; **Cadrer ce repère** rapproche la vue du détail actif, et **Vue d'ensemble** cadre les repères du filtre. Un cercle rend le repère actif visible même s'il est minuscule. La touche F recadre le modèle entier, ou les morceaux visibles si d'autres sont masqués.

Les repères sont visibles **à travers la pièce**, en affichage rapide comme en rendu réaliste. Ils servent à l'inspection, sans modifier le modèle ni ses exports. Un repère représente une arête, une face, un sommet ou un croisement : un trou peut avoir plusieurs repères, et un morceau minuscule plusieurs faces. L'affichage est limité à 2 000 repères par catégorie pour garder la vue réactive ; le bilan indique quand cet affichage est limité. Les totaux restent complets, sauf si le contrôle des croisements lui-même est annoncé partiel. Les repères sont recalculés après une retouche ou une annulation, à l'ouverture de l'onglet *Modèle*.

### Rendu réaliste

Touche R ou bouton ✨ : un lancer de rayons sur la carte graphique (éclairage studio à trois boîtes à lumière, ombres douces, reflets, sol) affine l'image tant que la vue ne bouge pas. La qualité (nombre d'échantillons) se règle dans *Apparence*, et *Enregistrer l'image…* sauve le rendu en PNG.

La section *Rendu réaliste* de l'onglet *Apparence* propose des matières toutes prêtes : plastique, bois (veines dans la masse, le long de la plus grande longueur), acier, or, cuivre (reflets colorés), résine et verre (la lumière traverse et se réfracte, et la teinte s'accumule avec l'épaisseur), lithophanie (éclairée par l'arrière, matière laiteuse : la lumière s'étale en traversant, les zones fines brillent et les épaisses restent sombres, comme une vraie lithophanie au mur). Les curseurs *Métal*, *Translucidité*, *Opacité* (par mm) et *Diffusion* (0 : limpide comme le verre ; 1 : laiteuse) permettent de les ajuster.

Le préréglage *Plastique* garde les couleurs du fichier. Les fichiers glTF/GLB gardent aussi leur matière : facteurs métal et rugosité, cartes métal/rugosité et de relief (pas les autres formats).

### Lithophanie

L'onglet *Lithophanie* transforme une image (PNG, JPEG ou WebP, à choisir ou à glisser dans la fenêtre) en plaque dont l'épaisseur suit la luminosité : clair = fin, sombre = épais. Se règlent la largeur et la hauteur de l'image, la largeur et la profondeur du cadre, les épaisseurs mini et maxi et le détail (distance entre deux points du relief, limitée par les pixels de l'image). Par défaut : image de 68 × 87 mm, cadre de 2 mm de large et 2 mm de profondeur, soit une plaque de 72 × 91 mm, avec des épaisseurs de 2,5 à 7 mm et un détail de 0,05 mm. Le bouton *Échanger largeur et hauteur* passe du portrait au paysage. **Générer** applique les réglages. Une image d'autres proportions est recadrée au centre, sans déformation.

La plaque s'affiche debout, éclairée par l'arrière dans le rendu réaliste, l'image à l'endroit côté relief. Elle s'exporte à plat, dos sur le plateau, par le menu *Exporter*, et sort « prêt à imprimer » au contrôle. L'orientation enregistrée par les téléphones est respectée, et le transparent compte comme du blanc.

#### Cadre d'aperçu

Pour voir le résultat final, **Choisir le cadre…** (onglet *Lithophanie*) charge le modèle de sa propre boîte ou de son cadre (GLB, OBJ, 3MF…, avec ses textures) et montre la plaque dedans. Le modèle du cadre marque la place de l'image par un rectangle seul (deux triangles qui ne touchent rien, comme l'image posée dans un modèle Blender) : la plaque prend cette place, le cadre est mis à son échelle (en largeur), et le côté du rectangle le plus proche du bord du cadre est l'avant ; si le relief dépasserait, le cadre avance d'autant. Dans le rendu réaliste, le cadre reste opaque avec ses textures et la lumière vient de l'intérieur de la boîte. Le cadre n'est qu'un décor : l'export, le contrôle et les retouches ne concernent que la plaque. Il est gardé d'une session à l'autre ; *Montrer la plaque dans le cadre* l'affiche ou le cache, *Retirer le cadre* l'oublie.

### Gravure laser (bois, cuir, ardoise)

L'onglet *Laser* prépare un fichier pour une graveuse laser (LightBurn, LaserGRBL, xTool Creative Space…), sans toucher au modèle 3D ouvert. Un aperçu à l'échelle, sur fond bois clair, montre le résultat et sa taille en mm.

- **Texte** : taper le texte (plusieurs lignes possibles, centrées), choisir la police (la même liste que pour le texte en relief) et la hauteur des majuscules. Enregistrement en **SVG** ou **DXF**.
- **Image** (PNG, JPEG, WebP) : largeur gravée, hauteur (0 : selon les proportions ; sinon recadrage au centre, sans déformation), gamma, inversion clair/sombre.
  - **PNG** : image en points avec sa résolution inscrite dans le fichier (254 dpi par défaut, un point tous les 0,1 mm), pour que le logiciel du laser la pose à la bonne taille. Rendu en **niveaux de gris** (laser à puissance variable), **tramage** (Floyd-Steinberg, points noirs ou blancs) ou **noir et blanc** au seuil choisi.
  - **SVG / DXF** : l'image est tracée en contours au seuil choisi (finesse 0,1 mm), pour les logos et dessins au trait. Le dessin garde le cadre de l'image : chaque forme reste à sa place.

Conventions : noir = pleine puissance, blanc = laser éteint, le transparent compte comme du blanc. En SVG, *Graver la surface* remplit les formes de noir (gravure en balayage) et *Suivre le contour* les trace d'un trait rouge fin (découpe ou marquage) : le logiciel du laser en fait deux calques. Le DXF (R12, en mm, calque `GRAVURE`) ne porte que des contours fermés, à remplir ou découper dans le logiciel du laser.

### Explorateur Windows

Onglet *Aide* › *Associer les fichiers 3D* (ou `orbite --register`) : tous les formats lus par Orbite ont un aperçu dans l'explorateur, avec couleurs et textures, et Orbite apparaît dans « Ouvrir avec ». Les extensions sans programme s'ouvrent directement par double-clic ; pour les autres, choisir *Ouvrir avec › Orbite › Toujours*. Tout est enregistré pour l'utilisateur seul, sans droits administrateur, et *Retirer l'association* (`orbite --unregister`) remet les réglages d'avant.

Les aperçus viennent de la petite DLL `orbite_thumbs.dll` (dossier `thumbs/`), qui confie le rendu à `orbite.exe --thumbnail` : un fichier abîmé ne peut pas bloquer l'explorateur.

La fiche affiche les dimensions, le nombre de triangles, le volume et la surface, utiles pour l'impression 3D.

### En ligne de commande

`--repair-folder` renvoie 0 si tous les modèles sont prêts ou réparés, 1 si l'un est en erreur ou si le bilan n'a pas pu être écrit, 2 si la réparation n'a pas suffi pour au moins un modèle.

```
orbite --info modele.3mf
orbite --convert modele.glb modele.stl
orbite --convert modele.glb modele.fbx
orbite --repair-all modele.stl repare.stl --complet --progression
orbite --repair-folder "D:\Modeles a imprimer"
orbite --repair-local modele.stl corrige-local.stl
orbite --check modele.stl --complet
orbite --repair-local modele.stl corrige-local.stl --complet
orbite --repair-crossings modele.stl corrige.stl 0.15
orbite --convert modele.obj modele.stl --ascii
orbite --simplify modele.stl leger.stl 50000
orbite --remesh modele.stl quads.obj 5000 35
orbite --check modele.stl
orbite --repair abime.stl propre.3mf
orbite --repair abime.stl propre.stl --garder-morceaux
orbite --repair abime.stl propre.stl --separer-contacts
orbite --hollow modele.stl evide.stl
orbite --hollow modele.stl evide.stl --paroi 1,5 --trous 3 --diametre 2,5 --finesse fine
orbite --render modele.stl image.png --matiere bois --echantillons 256 --taille 1280x800 --vue iso
orbite --lithophane photo.jpg plaque.stl
orbite --lithophane photo.jpg plaque.stl 87 68 2 2
orbite --lithophane photo.jpg plaque.stl 150 100 2 4 0.8 3.2
orbite --render photo.jpg apercu.png
orbite --cut grand.stl morceau.stl --axe z --position 80
orbite --cut grand.stl morceau.3mf --axe x --position 0 --tenons 2 --diametre 6 --hauteur 8 --jeu 0.15 --carre
orbite --laser photo.jpg gravure.png --largeur 120 --rendu tramage --dpi 254
orbite --laser logo.png logo.svg --largeur 80 --seuil 50
orbite --laser-texte "Atelier Bois" plaque.dxf --taille 15 --police "DejaVu Sans Bold"
```

`--simplify` vise un nombre de triangles ; `--remesh` un nombre de faces, avec en option l'angle (en degrés) au-delà duquel une arête est gardée vive. `--check` affiche le bilan pour l'impression 3D ; `--repair` répare puis enregistre (`--garder-morceaux` conserve les petits morceaux et microvolumes attachés ; `--separer-contacts` active la réparation approfondie). `--hollow` évide pour la résine (paroi de 2 mm et 2 trous de 3 mm par défaut ; `--trous 0` : aucun trou) et affiche la résine avant et après, la position des trous et le contrôle. `--render` calcule une image réaliste sans ouvrir de fenêtre : `--matiere` (plastique, bois, acier, or, cuivre, resine, verre, lithophanie), `--vue` (iso, face, dessus, droite, gauche, arriere, dessous), `--contre-jour` pour éclairer par l'arrière. `--lithophane` prend en option, en mm : largeur et hauteur de l'image, largeur et profondeur du cadre, épaisseurs mini et maxi (sans rien : les réglages par défaut ; la largeur seule : la hauteur suit les proportions de l'image) ; `--render` accepte aussi directement une image, et montre sa lithophanie aux réglages par défaut (pour un fichier déjà exporté : `--render plaque.stl apercu.png --matiere lithophanie --vue dessus`). `--cut` coupe en deux et écrit `morceau-1.stl` (côté négatif de l'axe) et `morceau-2.stl` ; options : `--axe x|y|z`, `--position` en mm (par défaut le milieu), `--inclinaison a/b` en degrés, `--sections "x,y,z;x,y,z"` (ne couper que les îlots de la section qui contiennent ces points, en mm), `--tenons auto|aucun|N` (par îlot), `--diametre`, `--hauteur`, `--jeu` (0,2 mm par défaut), `--carre`, `--tenons-cote-positif`, `--ascii`. `--laser` écrit une image pour graveuse laser, au format de l'extension (`.png` en points, `.svg` ou `.dxf` en contours tracés) ; options : `--largeur` et `--hauteur` en mm, `--dpi`, `--rendu gris|tramage|seuil`, `--seuil` en %, `--gamma`, `--inverser`, `--contour` (SVG : trait rouge au lieu du remplissage). `--laser-texte` écrit un texte en `.svg` ou `.dxf` (`--taille` : hauteur des majuscules en mm, `--police` : nom ou fichier de police, `--contour`).

### Pilotage par un assistant (MCP)

`orbite --mcp` lance un serveur [MCP](https://modelcontextprotocol.io) sans fenêtre, sur l'entrée et la sortie standard. Pour l'inscrire dans Claude Code :

```
claude mcp add -s user orbite -- C:/chemin/vers/orbite.exe --mcp
```

Un seul modèle est ouvert à la fois. Rien n'est écrit sur le disque avant `export_model` ou un `render` avec un chemin, et ces deux outils refusent d'écraser un fichier sans `overwrite`. Longueurs en millimètres.

| Outil | Rôle |
| --- | --- |
| `open_model`, `model_info` | Ouvrir un fichier, lire ses dimensions, faces, volume, surface |
| `check_model`, `list_defects` | Contrôler pour l'impression, situer les défauts |
| `repair_model`, `rebuild_volume` | Réparer comme le bouton Réparer ; reconstruire tout le volume en secours |
| `resize_model`, `simplify_model`, `remesh_quads` | Redimensionner, alléger, refaire en quads |
| `hollow_model` | Évider pour la résine : paroi, trous de drainage automatiques ou aux points donnés, résine avant et après |
| `cut_model` | Couper en deux avec tenons et trous, et enregistrer chaque moitié |
| `list_pieces`, `delete_piece` | Lister et retirer les morceaux séparés |
| `unite_piece` | Rapprocher un morceau séparé et le souder au reste du modèle |
| `undo` | Annuler la dernière retouche (12 au plus) |
| `export_model` | Enregistrer le modèle ou un morceau, format choisi par l'extension |
| `render` | Rendu réaliste, renvoyé dans la réponse : vue, angles, cadrage sur un point, matière |
| `create_lithophane` | Créer une lithophanie depuis une image |
| `export_laser` | Fichier pour graveuse laser depuis un texte ou une image : PNG en niveaux de gris, tramage ou noir et blanc, ou SVG / DXF en mm |
| `show_in_window` | Montrer le modèle dans une fenêtre Orbite, indépendante du serveur |

Les calculs longs envoient leur progression et s'annulent par `notifications/cancelled`. Le serveur ne pilote pas une fenêtre déjà ouverte.

## Compiler

```
cargo build --release
```

L'exécutable se trouve dans `target/release/orbite.exe`. L'icône (`assets/`) a été dessinée avec VectorCraft (source `icon.vectorcraft`).

### Mac et Linux

Prévu pour Mac et Linux, mais pas encore essayé sur ces systèmes. Même commande ; l'exécutable s'appelle `target/release/orbite`.

- Affichage par Metal (Mac) ou Vulkan / OpenGL (Linux), au lieu de DirectX 12.
- Les miniatures et « Ouvrir avec » (`--register`) sont propres à l'explorateur Windows : la bibliothèque `thumbs` est vide ailleurs.
- *Envoyer au trancheur* trouve les applications de `/Applications` sur Mac ; sous Linux, les AppImage et dossiers de `~/Applications`, `/opt` et `~/.local/bin`, les raccourcis Flatpak, et `prusa-slicer`, `cura`, `orca-slicer`, `bambu-studio`… dans le `PATH`. Sinon, choisir le programme à la main.
- Les dossiers s'ouvrent avec le Finder (`open`) ou le gestionnaire de fichiers (`xdg-open`).
- Sous Linux, il faut les bibliothèques de fenêtre habituelles (X11 ou Wayland, `libxkbcommon`) et un pilote Vulkan ou OpenGL.

Les tests de contrôle, réparation, mesure, gestion des morceaux et export FBX s'exécutent avec `cargo test --release -p orbite`. Ils couvrent notamment les coutures d'attributs, les ouvertures partielles, les microvolumes attachés, la séparation des contacts, les croisements et recouvrements coplanaires, le contrôle partiel, les cavités d'une reconstruction, une nappe repliée, le transfert des couleurs et textures et la borne mémoire de la grille. La correction locale est vérifiée sur des volumes croisés, coplanaires ou repliés, avec conservation des faces et attributs hors zone, des quads et des textures ; les contacts par sommet et par arête ont des cas dédiés, ainsi que leur combinaison avec des volumes croisés et la conservation exacte des attributs sur une pièce distante. Les parcours des vrais boutons egui sont exécutés sans fenêtre : séparation des onglets Modèle/Retouche, sélection et gestion des morceaux, exports, bouton Réparer unique, analyse complète avant réparation, correction locale/annulation, mesure par deux clics dans le viewport, puis redimensionnement uniforme/annulation. Le calcul 2 mm vers 3 mm est vérifié en unités millimétriques et glTF. Les FBX sont relus par un lecteur indépendant pour vérifier les quads, dimensions, axes, normales, couleurs, UV et images intégrées.

## Performances

Sur un modèle STL de 5,9 millions de triangles : ouverture en environ 0,6 s, rotation fluide. Le chargement et l'export se font en arrière-plan, l'interface reste réactive, et l'image n'est recalculée que lorsque la vue change.

Rendu réaliste : une pièce mécanique est nette (512 échantillons) en moins de 6 s ; un modèle texturé de 3,1 millions de triangles en moins de 14 s, préparation comprise. Remaillage : 2 000 à 8 000 quads en 0,5 à 4 s selon le modèle.

## Licence

MIT, voir [LICENSE](LICENSE).
