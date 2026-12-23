# Phonie T‑Deck : notes de reprise

**23 décembre 2026** · Étapes 0 et 1 du [plan](PLAN_PHONIE_TDECK_fr.md)

## État

**Étape 1 validée sur T‑Deck Plus 433.** La boucle micro → PSRAM → haut-parleur fonctionne, la voix relue est intelligible et à un niveau jugé bon par Fabrice. 21 cycles réussis sur 21, dont 9 carte ouverte et 2 avec extinction de l'écran pendant la relecture. Bips, clavier, carte et réception APRS vérifiés.

## Réglage retenu

- **Micro :** ES7210 à 24 dB, voie TDM 1. À 18 dB, la voix normale restait en butée du gain de relecture.
- **Traitement avant relecture :** retrait du continu, passe-haut 300 Hz, présence +6 dB vers 2 kHz, compresseur (attaque 5 ms, relâchement 60 ms, montée du gain 50 ms, cible environ −9 dBFS, gain ×1 à ×16), porte de bruit à 2,5 fois le bruit de fond mesuré à chaque prise, limiteur doux au-dessus de 24 000.
- **Fin de prise :** les 100 dernières ms (relâchement du bouton) sont coupées, fondu de 10 ms au début et à la fin.
- Ce traitement servira aussi avant l'encodage, à l'émission.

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
- **Micro :** la voix est sur les voies TDM 0 et 1, les voies 2 et 3 ne portent que du bruit. À 30 dB, six essais sur les neuf où la voix est nette saturent ou presque (crêtes de 27 000 à 33 000), les trois derniers non (10 000 à 21 000). À 18 dB, crêtes de 2 100 à 2 300 en voix normale et gain de relecture en butée (×8). À 24 dB, crêtes de 3 000 à 4 800 en voix normale et 9 000 à 10 000 en voix forte, sans saturation.
- **Traitement :** gain moyen du compresseur de 12 à 15,6 en voix normale, 7 à 9 en voix forte ; niveau moyen de sortie de 6 500 à 8 000 ; crêtes tenues sous 32 767 par le limiteur. Le bip (sinusoïde pleine échelle à 1,1-1,5 kHz) reste plus fort que la voix : c'est attendu.
- **Carte ouverte (cycles 6 à 14) :** RAM interne libre stable à 185 439 octets dès le cycle 8, PSRAM 2 073 216, plus grand bloc 98 304, minimum 26 044. CPU maintenu à 240 MHz par la carte après chaque cycle.
- **Mode éco de l'écran :** extinction pendant la relecture sans trou audio (cycles 20 et 21). Pendant une capture, l'écran ne s'éteint pas : le doigt sur « MIC » compte comme activité. À revoir si le PTT passe sur une touche ou un bouton physique. « MIC » répond après chaque déverrouillage.

## Reste à faire

1. Savoir si les appuis « trop courts » étaient de simples tapotements ou un défaut du tactile.
2. Expliquer l'écart du plus grand bloc interne : refaire plusieurs démarrages de chaque version.
3. Compiler `crowpanel_advance_35` et `ttgo_t_deck_plus_868`, touchés par le changement mais pas encore vérifiés.
4. Avant l'étape 3, intégrer l'émission LoRa non bloquante (`feature/non-blocking-tx`), absente de cette branche.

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
