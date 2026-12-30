# HD2 Ragdoll Overhaul · 4.6.0

En mode 3, les rotations des os sont converties dans les repères des segments natifs. Les poses locales et les deux états d’interpolation sont synchronisés. Au chargement, le plugin reconnaît les anciennes poses XPBD par les axes des huit segments des membres et les corrige en mémoire. Les poses incomplètes ou ambiguës restent sous le contrôle du jeu. Le format de sauvegarde et le code d’écriture du jeu sont inchangés.

Pour mettre à jour la version 4.2.1, remplacer uniquement scripts/HD2.RagdollOverhaul.asi et conserver le fichier INI. Le journal indique « load: XPBD pose converted to native segments » pour chaque pose convertie si la trace est active.

Le test facultatif tests/reload.py reçoit en argument une copie d’une sauvegarde rapide contenant des poses XPBD 4.2.1, puis éventuellement le chemin du client GOG. Il émule la lecture, la reconstruction et un cycle d’écriture et de lecture des squelettes en mémoire, sans écrire de sauvegarde.

Plugin ASI 32 bits pour **Hidden & Dangerous 2 · Sabre Squadron**, client GOG *Courage Under Fire*. Destiné au solo (retirer avant le multijoueur).

## Réaction aux obstacles

Sur un bras ou une jambe, le premier contact pendant l’ouverture confie le mouvement à la physique et conserve temporairement les cibles de rotation des membres libres. Un contact du tronc, du bassin ou de la tête, ou la perte de l’appui du pied porteur, met fin au guidage. La main peut prendre appui selon les réglages de saisie existants. Au sol, le solveur réduit les efforts qui poussent une articulation dans un obstacle et laisse le mouvement inverse libre.

Les corps déjà immobilisés et encore suivis par le plugin servent d’appuis fixes à proximité. Les corps en mouvement ne se repoussent pas mutuellement. Les poses restaurées par le moteur sans simulation XPBD active ne sont pas ajoutées à cette liste. Le journal indique les groupes interrompus dans `blocked` (masque 1 tronc ou fin du guidage, 2 et 4 bras, 8 et 16 jambes). Le champ `guided` vaut 1 pendant le guidage partiel.

La 4.6.0 renforce l’agonie au sol (`ground` 0 à 7 : ajout de la saisie de blessure `CLUTCH` adaptée à la zone touchée, retournement `ROLL` plus marqué, recroquevillement fœtal `CURL` et relâchement passif) et ajoute une élasticité passive des tissus mous en fin d’amplitude articulaire sur les 16 articulations (notamment épaules, coudes et poignets, avec couplage abduction/extension à l’épaule).

La 4.5.2 pose les corps à plat, sur le dos comme sur le ventre : les sphères de contact suivent l’épaisseur de l’uniforme, bien plus forte devant que derrière les os. Pour l’installer depuis la 4.5.0 ou la 4.5.1, remplacer uniquement le fichier ASI.

Pour passer de la 4.4.0 à la 4.5.0, remplacer le fichier ASI. Pour une agonie plus longue, porter aussi `ReactionMs` à `5200` dans l’INI déjà installé.

## Chutes procédurales

Le profil expressif utilise `Mode=3`. Pour 65 % des chutes éligibles, le plugin anime la pose courante pendant 0,16 à 0,52 s avant de transmettre les vitesses au solveur. Les autres passent directement en physique. Une pose trop basse, un nouvel impact ou un obstacle peuvent court-circuiter cette phase. Le plugin conserve le traitement du jeu pour les véhicules et les squelettes incompatibles.

Trois variantes de rythme combinent recul, contrebalancement et torsion. La direction est continue dans le repère du bassin. Les sept catégories sont la tête, le torse, chaque bras, chaque jambe et le souffle. Aucun clip de mort du jeu ne sert à produire ces mouvements.

Avec `ReactionMode=3`, le contact du tronc ou du bassin déclenche une agonie différée : jusqu’à trois contractions lentes et marquées, chacune suivie d’un relâchement passif sous la gravité et les tendons. `ReactionMs` règle la durée de la séquence, raccourcie au besoin pour finir avant 7,5 s. Le journal indique le geste choisi dans le champ `ground`. Les valeurs de 0 à 7 correspondent à l’immobilité, au retournement sur le flanc, à la jambe qui se replie, à la crispation des bras, à la flexion, à l’extension, au recroquevillement fœtal et à la saisie de la blessure (`CLUTCH`, orientée selon la zone d’impact). Les contraintes physiques peuvent limiter le mouvement. Les réactions ne recommencent pas lors du réveil du corps.

Pour une première installation, copier les deux fichiers de scripts après avoir fermé le jeu et sauvegardé les anciens fichiers. Pour conserver un INI personnalisé, reporter les réglages ci-dessous. `ProceduralPercent=0` rétablit la chute immédiate.

- **Auto-collision calibrée sur l’épaisseur réelle des uniformes (104 paires)** — Séparation stricte entre les rayons d’auto-collision `selfRadius` (mesurés sur les maillages `.4ds` en uniforme/manteau : torse `0,146 m`, abdomen/bassin `0,138 m`, cou `0,072 m`, bras `0,062 m`, avant-bras `0,052 m`, mains `0,042 m`, cuisses `0,088 m`, tibias `0,070 m`, bottes `0,050 m`) et les 24 sondes de collision sol/murs inchangées (zéro lévitation au sol), suppression de la réduction `0,82×`, raideur d’auto-collision resserrée (`alphaTilde = 3.0e-5 / h^2`), ajout de 26 paires manquantes (cou/col, bassin/abdomen vs haut du bras, mains vs biceps et pieds) et frottement statique tissu-sur-tissu.
- **Zéro sursaut initial (`selfSlack`)** — Relâchement progressif des chevauchements initiaux de pose (ex. mains saisissant un fusil à `t = 0`).
- **Correction du réveil tardif après `8,5 s`** — `lastWakeAge` / `wokenFromSleep` permettent à un cadavre endormi depuis plus de `8,5 s` de réagir à une balle ou une explosion et de se rendormir sans rejouer les réflexes d’agonie.
- **Corrections complémentaires** — Sortie d’eau (`inWater`), lecture d’abdomen hybride sur le nœud canonique `13`, éviction circulaire des slots actifs et suppression du code mort.

**Validation effectuée hors jeu en émulation x86 Unicorn + tests numériques/collision complets (aucun lancement de partie).**

## Ce que change le solveur v4.2.0 (`Mode=3`)

1. **17 corps rigides articulés + 16 articulations anatomiques 6-DOF** — Bassin, abdomen, thorax, cou, tête, bras, avant-bras, mains, cuisses, tibias et pieds disposent chacun d’une masse physique réelle (~84 kg total) et d’un tenseur d’inertie principal (torsion longitudinale, flexion/extension, abduction).
2. **Fréquence continue 120 Hz + interpolation plein taux** — Remplace la cadence native par blocs de `100 ms` : les 17 corps avancent par pas fixes de `8,333 ms` avec interpolation quaternion/position à chaque frame (158+ Hz fluides), et bruitage sonore natif à l’impact (`0x7CE260`).
3. **Auto-collision capsule-vs-capsule calibrée uniforme (`SelfCollision=1`, 104 paires)** — Empêche les bras, avant-bras, mains, jambes, bottes et vêtements/manteaux de traverser le torse ou de se croiser tout en gardant les contacts sol/mur exacts.
4. **Frottement de Coulomb local + rebond réaliste** — Plus de freinage global `supportCount` qui ralentissait des membres encore en l’air, et plus de rebonds élastiques : les corps mordent le sol (`GroundFriction`, `ReboundPercent`) et s’immobilisent par critère d’énergie réelle.
5. **Contrôleur biomécanique actif (Euphoria)** — Couples articulaires bornés en N·m pilotant :
   - **Tête (`HIT_HEAD`)** : relâchement à la transition vers la physique.
   - **Appui & pas de rattrapage (`StumbleStep`, `FootPlantMs`)** : calcul du centre de masse et bascule dynamique du pied libre vers le *Capture Point* avant de céder.
   - **Parade au sol (`BraceStrength`)** : extension du bras vers la direction de chute, flexion du coude amortissante et extension du poignet.
   - **Saisie de rebord/mur (`GripStrength`, `GripMs`)** & **mouvements résiduels (`ReactionMode`)**.
6. **Synchronisation moteur complète** — Synchronise `P[0..15]`, `S[0..10]`, `actor+0x30`, la détection d’eau (`flags & 0x10000`), la mise en veille (`C+0x68D0=0`) et le réveil immédiat sur impact de balle ou souffle (`0x7B36C4`, `0x7B89DC`), avec repli automatique en `Mode=2` pour véhicules ou rigs incomplets.

## Modes et profils sous Lutris

Fermer le jeu. Depuis le dossier `plugin` :

- Installation / mise à jour : `bash installer.sh upgrade [naturel|observation|expressif]`

| Mode | Rôle |
|---|---|
| `Mode=0` | Désactivé |
| `Mode=1` | Observation native sans modification |
| `Mode=2` | Ancien mode hybride Verlet v3 |
| `Mode=3` | **Solveur 17 corps rigides XPBD + Euphoria v4 (défaut / Expressif)** |

## Réglages notables (`[Ragdoll]`)

| Clé | Naturel | Expressif | Effet |
|---|---:|---:|---|
| Mode | 3 | 3 | `3` = Solveur 17 corps rigides XPBD |
| GravityPercent | 125 | 135 | Gravité (`100 = -9,81 m/s²`) |
| ReboundPercent / GroundFriction | 12 / 80 | 10 / 85 | Impact sourd et adhérence Coulomb locale |
| SelfCollision | 1 | 1 | Auto-collision capsule-vs-capsule |
| ProceduralPercent / MotionCarry | 65 / 85 | 65 / 90 | Part animée et transfert de vitesse en pourcentage |
| EuphoriaStrength / StumbleStep / BraceStrength | 80 / 75 / 85 | 95 / 85 / 90 | Chorégraphies procédurales actives, pas de rattrapage, parade au sol |
| FootPlantMs | 360 | 440 | Durée d'appui des chorégraphies procédurales (`STAGGER`/`KNEE`/`FOLD`) |
| ReactionMode / ReactionStrength / ReactionMs | 3 / 80 / 5200 | 3 / 90 / 5200 | Agonie au sol, intensité des contractions et durée en ms |
| Trace | 1 | 2 | Niveau de journalisation (`HD2.RagdollOverhaul.log`) |

## Vérification hors jeu

Compilation et suite complète : `bash build.sh && bash test.sh` ([resultats.txt](tests/resultats.txt)).
Vérifier dans `scripts/HD2.RagdollOverhaul.log` les lignes `HD2 Ragdoll Overhaul 4.6.0 | mode=3`, `SHA256 OK`, `ready: 13 calls`, puis `solver=xpbd17` (`mode=4`).
