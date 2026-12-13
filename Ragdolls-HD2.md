# Les ragdolls de Hidden & Dangerous 2
*Sabre Squadron · Édition GOG Courage Under Fire · Client Windows x86*

La chute d’un personnage peut suivre deux voies. Le jeu peut lire une animation ou calculer le mouvement à partir de la pose courante. Dans le second cas, il déplace 16 points, corrige les écarts de longueur et d’orientation de 11 segments, traite les contacts, puis reporte le résultat sur 23 nœuds du squelette. Certaines animations peuvent céder la main à la physique en cours de lecture.

<!-- figure:corps -->

## Pourquoi deux chutes peuvent différer
Le jeu conserve une partie du déplacement initial et répartit une sollicitation entre plusieurs points à l’aide de nombres pseudo-aléatoires. Le décor modifie ensuite les positions et les vitesses. Un avant-bras retenu par un obstacle contraint le coude, ce qui peut déplacer le bras et changer l’orientation du haut du corps. Cet exemple illustre les dépendances du calcul.

## Ce qui a été vérifié
**Code.** Le profil Lutris et le manifeste GOG désignent tous deux `HD2_SabreSquadron.exe`. Les adresses de ce rapport appartiennent à cette version. Les rôles anatomiques et noms de variables sont reconstruits.

**Essais.** Des routines x86 du client ont été exécutées en mémoire sur des entrées contrôlées. Les mesures portent sur ces routines et sur les archives locales. Aucune partie n’a été lancée et aucune scène réelle n’a été chronométrée.

**Lecture.** Les pages 2 à 4 décrivent le squelette, la transition et le temps. Les pages 5 à 9 détaillent le calcul. La page 10 suit une animation réelle. La page 11 donne les preuves et les contrôles reproductibles.

---
# Du squelette aux points physiques
*Construction · 0x79C780 et 0x7C11F0 · Contrôle rig*

Le contrôleur humain utilise deux arbres. Les segments S déterminent les repères et les nœuds graphiques à entraîner. Les points P portent les positions successives. Plusieurs segments peuvent se partager un point, comme au coude. A et B désignent les deux chaînes homologues, sans présumer du côté gauche ou droit dans la vue du joueur.

| ID | Région | Parent S | Points | Axe du modèle | Nœuds entraînés |
|---|---|---|---|---|---|
| S0 | Bassin et tronc bas | — | 0 → 1 | a → d1 | a, b, c1, c, d1 |
| S1 | Thorax | 0 | 1 → 2 | d → e | d, k, g, e |
| S2 | Cou et tête | 1 | 2 → 3 | e → f | f1, f |
| S3 | Bras A | 1 | 4 → 5 | l → m | l |
| S4 | Avant-bras A | 3 | 5 → 6 | m → n | m, n |
| S5 | Bras B | 1 | 7 → 8 | h → i | h |
| S6 | Avant-bras B | 5 | 8 → 9 | i → j | i, j |
| S7 | Cuisse A | 0 | 10 → 11 | s → t | s |
| S8 | Jambe A | 7 | 11 → 12 | t → u | t, u |
| S9 | Cuisse B | 0 | 13 → 14 | o → p | o |
| S10 | Jambe B | 9 | 14 → 15 | p → q | p, q |

## Pourquoi 16 points pour 11 segments
Les 15 liens de parenté entre points comprennent quatre décalages d’attache. P4 et P7 partent de P2 vers les épaules. P10 et P13 partent de P0 vers les hanches. Ces quatre liens ne constituent pas des segments supplémentaires. La structure complète peut être réduite. L’initialisation teste, entre autres, la validité de repères terminaux et peut libérer S2 et P3 à 0x7B1D7D–0x7B1D9A.

## Organisation mémoire
À partir du contrôleur C, les 11 pointeurs de segments commencent à `C+0x6848`, les 16 pointeurs de points à `C+0x6874`. Les racines sont à `+0x68B4` et `+0x68B8`. Les deux constructeurs demandent un alignement de 16 octets.

**Segment, 0x280 octets.** Parent à +0x04, trois enfants possibles à +0x08…10, indices d’axe à +0x190 et +0x194, nombre de nœuds, indices et matrices à +0x1A4…1AC, extrémités à +0x1F0 et +0x1F4. Voir 0x7C54E0, 0x7C5740 et 0x7C5A80.

**Point, 0x160 octets.** Jusqu’à quatre références de segments à +0x04…10, parent à +0x14 et trois enfants à +0x18…20. Le constructeur 0x7C61B0 initialise les deux positions avec la même valeur. Les décalages entre repères sont calculés à partir des matrices des segments.

---
# Quand la physique prend la main
*Sélection · 0x74EC68 → 0x7B0D70 · Mise à jour à partir de 0x7A7AAA*

La routine 0x7B0D70 reçoit cinq arguments. Les usages observés correspondent à un masque, un pointeur vers un vecteur, une animation éventuelle, un mode et un contexte optionnel. Le même point d’entrée sert à démarrer une chute et à changer de voie en cours de mouvement.

## La décision dans le client
| Condition, dans l’ordre du code | Conséquence vérifiée |
|---|---|
| Le bit 0x02 de [0x982100] est nul | C+0x68D0 passe à zéro et la routine retourne. |
| Mode 4 | Accès direct à la branche dynamique 0x7B1785. |
| Autres modes | Des tests de contexte peuvent privilégier la physique. |
| Chemin 0x7B1073, animation nulle | Le saut à 0x7B1785 déclenche aussi la physique. |
| Chemin 0x7B1073, animation valide | Le contrôleur conserve le pointeur et prépare la pose animée. |

Les tests intermédiaires lisent notamment un vecteur de vue probable, une distance au carré comparée à 100, des bits de l’objet associé et le résultat de 0x6B3700. Réduire cette sélection à une règle de distance unique serait inexact. Le sens exact des modes 1 à 3 et leur lien avec les réglages du jeu restent à établir.

## Voie animée
Le code parcourt 23 entrées espacées de 0x440 octets et conserve leurs transformations. Il remet le compteur `+0x674C` à zéro. À 0x7B40E0, il ajoute au compteur environ 1,5 fois la durée lue à `+0x62B4`, borne le temps d’échantillonnage à la durée du clip et calcule un poids plafonné à 1 sur 300 unités de temps. La routine 0x7B7870 recherche les pistes par nom et traite la hiérarchie.

## Passage en dynamique
Les appels à 0x7B4422, 0x7B48FD, 0x7B4CEA et 0x7B4D9D repassent par le sélecteur avec mode 4 et animation nulle. Cela démontre une transition possible. Une autre sortie, à 0x7B76EA, efface directement le bit d’activité. La transition physique n’est donc pas systématique.

**Exemple de lecture.** Pour le mode 3, 0x7B4192 ouvre une branche qui peut rappeler le sélecteur. À 0x7B4422, les arguments sont alors (1, vecteur, 0, 4, 0). L’animation précédente disparaît du champ +0x6744 à 0x7B1853. Au prochain passage, le contrôleur suit la voie dynamique.

**État commun.** Les deux branches posent le masque 0x200 dans `C+0x6304`. À la mise à jour, `C+0x6744` non nul conduit à l’animation. Sinon, le facteur global `C+0x68D0` doit dépasser environ 10⁻⁸ pour que la simulation avance. L’arrêt du calcul et la suppression du personnage sont des opérations distinctes.

---
# Le rythme du solveur
*Ordonnancement · 0x7A7BF4–0x7A7D2D et 0x7C7C40 · Contrôle cadence*

Le client sépare le temps du calcul physique du temps d’affichage. Il soustrait la durée écoulée au compteur R. Quand R atteint zéro ou devient négatif, il ajoute 100 et demande une avance de 100 ms. Le chemin examiné effectue une seule avance par passage. Aucune boucle de rattrapage n’apparaît à cet endroit.

```
R = R - durée_ms                         # C+0x68E8
si R <= 0 :
    R = R + 100
    conserver_pose()                     # 0x7CDEF0
    actualiser_appuis(100)               # 0x7CDCA0
    simuler(100)                         # 0x7C7C40
    conserver_nouvelle_pose()            # 0x7CDFD0
interpoler(1 - 0.01 * R)                 # 0x7CE0F0
appliquer_au_modèle(racine, 1.0)         # 0x7C5D10
```

## De trois à six sous-pas
Le pilote lit `[C+4]+0x22C`. Les tests sont successifs, le dernier bit reconnu prévaut. La durée interne est h = 100 / (1 000 × N) secondes. La passe de contacts 0x7CC1B0 intervient aux indices impairs ainsi qu’au dernier indice, comptés depuis zéro.

| Masque isolé | N | h en ms | Indices avec contacts |
|---|---|---|---|
| 0 ou 0x10 | 6 | 16,67 | 1, 3, 5 |
| 0x20 ou 0x40 | 5 | 20,00 | 1, 3, 4 |
| 0x80 ou 0x100 | 4 | 25,00 | 1, 3 |
| 0x200 ou combinaison 0x3F0 | 3 | 33,33 | 1, 2 |

## Ordre observé dans chaque sous-pas
1. Ajouter les contributions temporaires, puis intégrer les points avec 0x7CDB90 et 0x7C7E50.
2. Recalculer les repères avec 0x7C8540. Parcourir les contraintes avec 0x7C8F70, puis pondérer les corrections de chaque point avec 0x7CBF40.
3. Aux indices prévus, corriger les contacts et recalculer les repères. Dans tous les cas, évaluer le repos avec 0x7CD690.

Lors d’un changement de N, le pilote transforme les facteurs globaux et locaux par `q' = 1 − (1 − q) × N_ancien / N_nouveau`. Le nombre de sous-pas a donc aussi un effet sur l’amortissement. La cause exacte des bits de sélection reste à établir.

---
# Comment commence la chute
*Initialisation · 0x7B1785–0x7B3442 · Contrôle distribution*

Le calcul reprend les repères du modèle. Par exemple, la translation de S0 à +0x90 devient la position de P0. Pour plusieurs extrémités, le code ajoute à l’origine du segment son axe à +0x80 multiplié par sa longueur à +0x184. Le corps conserve ainsi la configuration qu’il avait au moment de la transition.

## Le mouvement hérité
Le code lit les composantes X et Z à partir de `C+0x63D0`. Si X² + Z² dépasse 25, il ramène approximativement la norme à 5. La composante verticale de ce terme vaut zéro. Il multiplie ensuite le vecteur par `[C+0x62B4] × 0,00055` et le soustrait à la position courante pour initialiser la position précédente. Un contexte non nul à l’entrée annule cette contribution. Voir 0x7B22A2–0x7B249F.

## La sollicitation locale
Le sélecteur 0x7B36D0 considère les six bits bas du masque. Il appelle trois fois le générateur pseudo-aléatoire 0x7E6393. Le tableau montre les écritures obtenues avec l’état initial 1 et le vecteur unitaire (1, 0, 0). Ces poids illustrent un tirage reproductible.

| Masque | Points destinataires | Parts mesurées, dans cet ordre |
|---|---|---|
| 0x01 | P3, P2 | 0,002269 et 0,997731 |
| 0x02 | P5, P6 | 0,002269 et 0,997731 |
| 0x04 | P8, P9 | 0,002269 et 0,997731 |
| 0x08 | P0, P1, P2 | 0,001690, 0,743329 et 0,254981 |
| 0x10 | P11, P12 | 0,002269 et 0,997731 |
| 0x20 | P14, P15 | 0,002269 et 0,997731 |
| 0x00 ou 0x03 | P1 | 1,000000 |

**Durée.** 0x7CDA70 range les contributions dans huit emplacements de 0x30 octets. Chaque entrée contient un point, un vecteur et une durée convertie en secondes. Le chemin à 0x7B341D passe 250 ms. À chaque sous-pas, le temps restant diminue de h. Une entrée expirée ou dont le point porte certains bits de contact est retirée.

**Cas distinct.** Deux emplacements à C+0x68E4 reçoivent des cibles de position. À 0x7CDB84, la durée est écrite via C+0x68E0, alors que la boucle à 0x7CDC0E la consulte via C+0x68E4. Les deux tableaux sont alloués séparément. La durée effective de cette seconde voie reste à confirmer.

**Conséquence.** Le vecteur alimente un cumul d’accélération réévalué sur plusieurs sous-pas. L’appeler directement une impulsion instantanée ferait perdre cette durée. L’ajout rétablit également à 1 les facteurs d’activité du corps et des points présents.

---
# Intégrer le mouvement des points
*Calcul libre · 0x7C7E50, branche 0x7C82B9 · Contrôle free_point*

Chaque point garde deux positions. La routine reconstruit sa vitesse à partir de leur différence. Une correction de position peut donc influencer le sous-pas suivant. Ce comportement est proche d’une intégration de Verlet en position, avec une vitesse intermédiaire explicite, des amortissements et un plafond vertical.

| Adresse relative | Contenu utilisé par l’intégrateur |
|---|---|
| P+0x30 et +0x40 | Position courante et position précédente |
| P+0x50 et +0x60 | Vitesse reconstruite et variation de vitesse |
| P+0x70 et +0x80 | Vitesse résultante et contributions locales cumulées |
| C+0x68C0 et +0x68D0 | Accélération commune et facteur global G |
| C+0x6910 et +0x6912 | Nombre d’appuis orientés vers le haut et indicateur spécial |

## Équations du chemin sans contact
```
v = (x - x_précédent) / h
si indicateur_spécial : v = 0.9 * v
v = G * (v + h * (accélération_commune + cumul_local))
v.y = min(v.y, 20)
v = v * (1 - 0.0375 * nombre_appuis)
x_précédent = x
x = x + h * v
cumul_local = (0, 0, 0)
```

La branche dynamique initialise l’accélération Y à −9. Le bit 0x1000 du premier argument ou un contexte non nul conduit à −9,81. Dans un autre chemin, le masque 0x8400 conduit à −2,25 et active l’indicateur spécial. Les contacts peuvent aussi le modifier. Les unités spatiales sont celles du moteur.

## Essai à h = 0,020 s, G = 1 et accélération Y = −9
| Vitesse Y initiale | Condition | Vitesse Y obtenue | Déplacement Y |
|---|---|---|---|
| 0 | Libre | −0,18 | −0,0036 |
| 3 | Libre | 2,82 | 0,0564 |
| 3 | Indicateur spécial actif | 2,52 | 0,0504 |
| 30 | Libre | 20,00 | 0,4000 |
| −30 | Libre | −30,18 | −0,6036 |
| 3 | Quatre appuis imposés | 2,397 | 0,04794 |

La limite de +20 concerne uniquement Y à ce stade. Le test négatif montre l’asymétrie. Avec quatre appuis, le facteur vaut 0,85. On retrouve bien 2,82 × 0,85 = 2,397 avant d’avancer le point.

---
# Conserver longueurs et articulations
*Contraintes · 0x7C8540, 0x7C8F70, 0x7CA7F0 et 0x7CA8D0 · Contrôle lengths*

Les deux extrémités donnent une direction u et une longueur L. À 0x7CA7F0, le code compare L à la longueur cible L₀. Si l’écart absolu atteint environ 0,001, il produit deux vecteurs opposés. Les autres étapes du solveur peuvent encore modifier le résultat.

```
L = S[+0x270]       L₀ = S[+0x184]       u = S[+0x200]
correction_A =  0.5 * (L - L₀) * u
correction_B = -0.5 * (L - L₀) * u
```

**Essai sur l’axe X.** Pour L₀ = 1 et L = 1,2, les sorties valent +0,1 et −0,1. À L = 0,8, les signes s’inversent. À 1,0005, les deux sorties restent intactes. À 1,002, les valeurs sont +0,001 et −0,001. Les essais utilisent deux emplacements initialisés à NaN pour distinguer une absence d’écriture d’une correction nulle.

## Les limites sont exprimées dans le repère parent
0x7CA8D0 projette l’axe du segment sur les trois axes de son parent par produits scalaires. Les comparaisons portent sur des composantes locales. Les triplets B et D ci-dessous se trouvent à +0x1B0 et +0x1D0. Un tiret indique une sentinelle NaN qui fait sauter le test. Le zéro est une vraie borne.

| S | B · seuils bas (x / y / z) | D · seuils hauts (x / y / z) | L₀ × | Épaisseur × |
|---|---|---|---|---|
| 0 | — / — / — | — / — / — | 1 | 3 |
| 1 | −0,5 / −0,7 / 0,3 | 0,5 / 0,7 / — | 1 | 3,2 |
| 2 | — / — / 0,707 | — / — / — | 3 | 5,5 |
| 3 | — / — / — | 0 / 0,707 / 0,8 | 1 | 1,5 |
| 4 | 0 / — / −0,5 | — / 0,1 / — | 1,25 | 1,5 |
| 5 | 0 / — / — | — / 0,707 / 0,8 | 1 | 1,5 |
| 6 | — / — / −0,5 | 0 / 0,1 / — | 1,25 | 1,5 |
| 7 | −0,5 / — / — | 0 / 0,707 / −0,15 | 1 | 1,5 |
| 8 | 0 / — / −0,707 | 0 / 0 / — | 1 | 1 |
| 9 | 0 / — / — | 0,5 / 0,707 / −0,15 | 1 | 1,5 |
| 10 | 0 / — / −0,707 | 0 / 0 / — | 1 | 1 |

Le constructeur précalcule √(1 − b²) pour plusieurs bornes b. Pour S2, z ≥ 0,707 correspond à environ 45° autour de l’axe local Z si les axes sont unitaires. Les autres lignes combinent plusieurs tests. Leur traduction en angles d’Euler indépendants serait trompeuse.

Les deux dernières colonnes sont des multiplicateurs de construction. Avant correction, l’épaisseur à +0x18C est initialisée à 0,2 fois la longueur de départ. Le coefficient distinct à +0x198 ne suffit pas à identifier une masse physique.

---
# Contacts et rebonds
*Environnement · 0x7CC1B0, 0x7CC3F0 et 0x7CCBA0 · Contrôle contact*

Le solveur corrige d’abord les positions. Lors de l’intégration suivante, un point marqué en contact peut aussi changer de vitesse. Cette séparation explique pourquoi un coefficient de rebond seul ne permet pas de prévoir la hauteur atteinte par le corps entier.

## Comment un point partagé est corrigé
Avant la passe géométrique, 0x7CBF40 calcule la moyenne pondérée des corrections à P+0xA0, +0xB0, +0xC0 et +0xD0 avec les poids S+0x198. Pour le corps complet, ces poids valent 2 pour les deux segments du tronc, 1 pour la tête et les bras, 2,5 pour les cuisses et 2 pour les jambes sous le genou.

**Essai weighted.** Avec les poids 2 et 1, les corrections (3, 0, 0) et (0, −3, 0) donnent (2, −1, 0). Si le point a un appui vertical et que la passe de contacts est active, la composante qui entrerait dans le sol est supprimée. Le résultat mesuré devient (2, 0, 0).

## Deux parcours du corps
**Points.** La passe efface le bit bas de `P+0x158` puis parcourt les 16 emplacements, en ignorant les pointeurs nuls. Pour chaque point présent, elle examine jusqu’à quatre segments et retient la plus grande épaisseur parmi ceux qui ont réellement ce point pour extrémité. La moitié de cette valeur intervient dans la requête géométrique. Le déplacement retourné s’ajoute à `P+0x30`.

**Segments.** Un second parcours des 11 emplacements prépare deux corrections par segment, une pour chaque extrémité. Ailleurs, 0x7CB970 et 0x7CBA30 parcourent des voisins dans la hiérarchie et comparent une distance à la demi-somme des épaisseurs. C’est un indice fort d’auto-collision sélective. Une couverture de toutes les paires n’est pas établie.

## Réponse à une normale
Si les deux bits bas de +0x158 sont tous deux nuls, le point suit la voie libre. Sinon la routine lit la normale n à +0x120. Pour un point entrant, v·n < 0, elle commence par la réflexion `v − 2(v·n)n`. Quand n.y dépasse 0,3, la routine sépare les composantes normale et tangentielle et consulte le code à +0x154. Une branche applique aussi un facteur 0,75 au terme tangentiel.

| Codes décimaux de 0x7CE420 | Facteur | Code testé | Sortie (X, Y) |
|---|---|---|---|
| Hors de 11 à 95 | 1,00 | 0 | (2, 3) |
| 11–20, 66–72, 85–95 | 0,50 | 11 | (2, 1,5) |
| 21–30, 38–65 | 0,25 | 21 | (2, 0,75) |
| 31–37, 73–84 | 0,75 | 31 | (2, 2,25) |

**Conditions mesurées.** La normale est (0, 1, 0), la vitesse incidente (2, −3, 0), h vaut 20 ms, G vaut 1, le cumul et la gravité sont nuls. Le bit de contact est imposé dans la mémoire de test. Pour une vitesse déjà sortante (2, 3, 0), les quatre essais conservent (2, 3, 0).

**Limites.** La table décrit des codes internes. Leur association à des matériaux nommés reste inconnue. Les appels à 0x718900 et les deux parcours établissent un traitement géométrique, sans identifier avec certitude la primitive exacte utilisée par le moteur de scène.

---
# Repos, réveil et pose affichée
*Activité · 0x7CD690 et 0x7CDCA0 · Sortie · 0x7CE0F0 et 0x7C5D10*

Le jeu ne fige pas nécessairement le corps dès son premier contact. Il combine un facteur local q par point, un facteur global G, l’orientation des normales et deux compteurs de temps. La valeur de G agit directement sur la vitesse lors du sous-pas suivant.

## Décroissance mesurée
À l’entrée en dynamique, q et G valent 1. Le délai à `C+0x68EC` vaut 1 et le compteur à `+0x68F0` vaut 4. Le premier décroît de h jusqu’à devenir négatif. Après ce délai, le code examine notamment la valeur absolue du champ +0xE4 du point, comparée à 0,48. Sa signification physique exacte reste incertaine.

Dans la branche de contact avec une vitesse exploitable et ce champ sous le seuil, q diminue approximativement de `0,01 × (v_normalisée·n)⁴`. Un indicateur spécial peut retirer 0,01 de plus. L’autre branche peut remonter q de 0,01 jusqu’à 1. Le compteur d’appuis augmente lorsque le point est marqué en contact et que n.y dépasse 0,5.

## La moyenne décide du ralentissement
Pour le chemin principal, 0x7CD690 additionne les q et divise par le nombre de points visités. À partir de 0,85, G remonte de 0,01, avec un maximum de 1. Sous ce seuil, en présence de contacts, la diminution utilisée est `0,001 + 0,02 × max(0, moyenne(n.y))²`. Un autre chemin retire 0,02 sans contact. Les petites valeurs sont ramenées à zéro.

| Essai à un point, G initial = 0,9 | q après | G après |
|---|---|---|
| Délai actif, q = 0,8, vitesse nulle | 0,8 | 0,9 |
| Délai écoulé, q = 0,9, vitesse nulle | 0,9 | 0,91 |
| Délai écoulé, q = 0,8, vitesse nulle | 0,8 | 0,879 |
| Délai écoulé, q = 0,8, vitesse Y = 1 | 0,790068 | 0,879 |

Un appui orienté vers le haut fait aussi décroître le second compteur après le délai initial. Sa valeur négative ouvre une voie d’amortissement supplémentaire. Le nombre 4 ne donne donc pas une durée universelle avant immobilisation. Le code suit en outre certains supports via +0x150 et leur position antérieure à +0x140. Un changement de support peut réactiver le calcul.

## Retour au modèle
Les poses encadrant le bloc sont conservées. 0x7CE0F0 interpole les orientations par `S_quat::Slerp`, reconstruit une matrice avec `SetRot3` et combine les translations. 0x7C5D10 appelle ensuite 0x7C5E20 et 0x7C5EF0 pour parcourir les segments et leurs nœuds liés. La pose graphique peut ainsi évoluer entre deux avancées physiques.

---
# Une animation de chute dans les archives
*Ressources · Tables/anim.sav · models/#death3.4ds et models/#death3.5DS*

Dans l’exemple #death3, la piste a contient déjà une chute complète. Sa coordonnée Y passe de 0,807 à 0,183. Les positions des marqueurs lie1 à lie4 restent fixes dans le repère du clip. Ce sont deux types de données distincts, même lorsqu’ils figurent dans le même fichier.

<!-- figure:clip -->

| Indice de clé | a · X | a · Y | a · Z | cameraFPV · Y |
|---|---|---|---|---|
| 0 | 0,000 | 0,807 | 0,000 | 1,537 |
| 20 | 0,071 | 0,806 | 0,323 | 1,428 |
| 40 | 0,462 | 0,180 | 0,740 | 0,269 |
| 60 | 0,292 | 0,200 | 0,743 | 0,165 |
| 83 | 0,330 | 0,183 | 0,757 | 0,176 |

**Format.** Le modèle 4DS v41 contient 30 nœuds. Le 5DS v122 de 40 885 octets possède 30 pistes dans le même ordre. La piste a porte 84 clés de rotation et 84 de translation, indexées de 0 à 83. Les nœuds r et v, enfants de q et u, n’ont pas d’entrée propre dans la table des 23 nœuds simulés. L’indice d’une clé ne permet pas à lui seul d’en déduire une durée en secondes.

## Du fichier au choix d’un clip
À partir de 0x7842BE, le lecteur appelle deux fois 0x783BC0. Chaque bloc fait 0x55F8 octets. Sa première zone regroupe 166 triplets de fiches de 28 octets. Chaque fiche porte un entier, un flottant et 20 octets de nom. Le chargement produit des entrées de 12 octets. Dans la première zone, à 0x74EB37–0x74EB73, le code accède au pointeur à l’offset `12 × (3 × ligne + colonne) + 8` puis le passe au sélecteur. #death3 est présent aux fiches 363 et 1149, ligne 121, colonne 0 dans chacun des deux blocs.

**Portée.** Sur 1 572 fiches, le filtre lexical du script retient 88 références vers 43 noms distincts. Les 43 clips sont présents dans models.dta. Parmi eux, 31 possèdent les quatre pistes lie et leurs 124 paires de positions sont identiques au début et à la fin. Leur fonction précise et la fréquence de lecture de chaque clip en mission restent inconnues.

---
# Reproduire et évaluer les résultats
*Périmètre · GOG 1576810170 · Sabre Squadron · Analyse locale en lecture seule*

## Version et méthode
Le profil Lutris utilise le préfixe `hidden-dangerous-2-courage-under-fire` et le manifeste GOG indique le même exécutable principal. Les adresses sont virtuelles, en hexadécimal, pour une base de 0x400000. Les rapports REA concernent les imports du client et les exports de LS3DF. Les interprétations du code proviennent du désassemblage x86 et des essais isolés.

```
HD2_SabreSquadron.exe · SHA-256
1eebde4710f800f712a05b1ecee2ba862c144f478df89b58e54c912e857ee78c
LS3DF.dll · SHA-256
12c61eed2aec0c45700ad0a5ddfd7cbb3cbf0ea15ec67de155790bb24e7756ee
```

## Contrôles fournis
Depuis le dossier du rapport, les commandes suivantes lisent les fichiers originaux de l’installation Lutris. Les deux scripts refusent les empreintes différentes. Les fichiers de référence sont déjà inclus dans le dossier `controles`.

```
P="$HOME/Games/gog/hidden-dangerous-2-courage-under-fire"
D="$P/drive_c/GOG Games/Hidden and Dangerous 2"
uv run --no-project --python 3.12 --with unicorn==2.1.4 --with pefile==2024.8.26 \
  python controles/sonder.py "$D/HD2_SabreSquadron.exe"
python3 controles/verifier_clips.py "$D"
```

**Code et essais.** Le script sonder.py décompresse le client en mémoire émulée de 0xBBA950 à 0xBBAA6E, avant résolution des imports. Pour la construction, il remplace les allocations et la géométrie de scène par des données synthétiques. Pour la cadence, il compte les appels sans exécuter leurs sous-routines. Les autres essais ciblent le calcul numérique. Les entrées et sorties sont dans mesures.json.

**Données.** Le second script vérifie quatre archives, lit leurs répertoires et décode les entrées retenues. Il émet clips.csv sur la sortie standard et le relevé controle.txt sur la sortie d’erreur. Les identifiants complets des preuves REA figurent dans client.json et ls3d.json.

## Sources et questions ouvertes
[Entretien avec Alexander Sila, animateur chez Illusion Softworks](https://games.tiscali.cz/rozhovor/hidden-dangerous-2-rozhovor-2_cast-229346) · L’auteur décrit en 2003 le rôle des contacts, de la direction et de l’intensité du mouvement ainsi que les limites articulaires. Cette déclaration sur le jeu initial ne tranche pas les chemins suivis dans l’extension. Le décodage des archives a aussi été recoupé avec le [lecteur DTA du projet OpenMF](https://github.com/MafiaHub/OpenMF-Archived/blob/master/components/dta/parser_dta.cpp).

**À vérifier en situation.** Une trace en mission devrait relever simultanément le mode, le pointeur de clip, le masque qui détermine N, N, G et les points actifs. Elle permettrait de relier les branches à des situations visibles. Le réseau, les autres éditions et l’effet du correctif grand écran n’ont pas été testés.
