# Phonie T‑Deck : notes de reprise

**23 décembre 2026** · Étapes 0 et 1 du [plan](PLAN_PHONIE_TDECK_fr.md) · Code au commit `168f7d9`

## État

La boucle micro → PSRAM → haut-parleur fonctionne sur T‑Deck Plus 433 : la voix est relue et intelligible. Le critère de passage de l'étape 1 n'est pas encore atteint, faute d'essais avec la carte ouverte.

Le firmware essayé est la première version (gain 30 dB, voie choisie automatiquement). Le commit `168f7d9` corrige ces deux points. Il compile, mais n'a pas encore été essayé sur l'appareil.

## Choix faits

- **Pilote I²S :** les bips passent au nouveau pilote d'ESP-IDF 5, car les deux pilotes ne cohabitent pas. Le T‑Deck Plus 868 et le T‑Deck GPS, en ESP-IDF 4.4, gardent l'ancien.
- **PTT :** bouton tactile « MIC ». En mode normal, le clavier signale les appuis, pas les relâchements.
- **Bips :** ignorés pendant l'enregistrement et la relecture.
- **CPU :** 240 MHz tant que la carte ou l'audio le demande (`POWER_Utils::cpuBoost` et `cpuRelax`).
- **Tampon :** 384 000 octets de PSRAM pendant un cycle, car les quatre voies de l'ES7210 sont gardées pour mesure. Le plan prévoyait 96 000 octets, pour une seule voie.

## Mesures

| Firmware | Binaire | RAM interne libre au repos | Plus grand bloc interne |
|---|---:|---:|---:|
| Témoin `b320085` | 2 996 096 | 190 191 | 77 824 |
| Bips migrés, sans phonie | 2 994 544 | 190 627 | 38 912 |
| Phonie, première version | 3 005 968 | 190 495 | 65 536 |

*(octets, un seul démarrage par version)*

- **Témoin, après fermeture de la carte :** 186 835 puis 186 567 octets de RAM interne libre, plus grand bloc inchangé. PSRAM libre carte ouverte : 2 044 Kio.
- **Phonie, écran d'accueil :** 19 appuis, dont 13 relus et 6 ignorés car plus courts que 0,2 s. Aucun débordement, trou audio, échec ni redémarrage.
- **Micro :** la voix est sur les voies TDM 0 et 1, les voies 2 et 3 ne portent que du bruit. À 30 dB, six essais sur les neuf où la voix est nette saturent ou presque (crêtes de 27 000 à 33 000), les trois derniers non (10 000 à 21 000). Le gain est passé à 18 dB et la voie 1 est fixée. Si la voix normale sort trop faible, essayer 24 dB.

## Reste à faire

1. Essayer `168f7d9` : niveau, clarté, voix normale et voix forte.
2. Dix cycles avec la carte ouverte, en relevant la mémoire.
3. Extinction de l'écran pendant une capture, puis pendant une relecture.
4. Vérifier bips (hauteur et volume comme avant), clavier, carte, balise et réception APRS.
5. Savoir si les appuis « trop courts » étaient de simples tapotements ou un défaut du tactile.
6. Expliquer l'écart du plus grand bloc interne : refaire plusieurs démarrages de chaque version.
7. Compiler `crowpanel_advance_35` et `ttgo_t_deck_plus_868`, touchés par le changement mais pas encore vérifiés.

## Commandes

```
pio run -e ttgo_t_deck_plus_433_voice -t upload
pio device monitor
```

Les mesures sortent sur le port série avec l'étiquette `Voice`. Ne pas utiliser `uploadfs`, qui remplace les réglages et les messages. L'appareil redémarre après un flashage et peut émettre une balise : garder l'antenne branchée.

## Remarques pour la suite du plan

- **Portée :** en théorie, SF5/BW500 perd environ 23 dB de sensibilité par rapport à SF12/BW125, et SF7/BW500 environ 18 dB. Tester tôt la liaison avec de simples paquets numérotés, avant l'étape 4.
- **Réglementation :** vérifier avant l'étape 3 la largeur de 500 kHz, le segment, l'identification et le statut du relais.
- **Compilation :** un changement de `platformio.ini` peut relancer une compilation complète. Ajouter Opus et Codec2 en une seule fois.
