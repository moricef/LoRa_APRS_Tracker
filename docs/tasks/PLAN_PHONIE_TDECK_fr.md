# Plan de développement de la phonie LoRa sur T‑Deck Plus 433

**23 décembre 2026 · Document de travail pour Fabrice, Codex et Claude Opus.**

**État** — Étude de faisabilité. Aucun essai de phonie effectué. Les profils et seuils ci-dessous sont des propositions.

**But** — Pouvoir tenir un QSO au PTT entre deux T‑Deck, d’abord en direct, puis via un relais de montagne. À terme, le Tracker doit pouvoir conseiller un profil à partir de la réception des balises APRS par le relais et le vérifier avant de donner la parole.

**Premier travail pour Claude Opus** — Réaliser les étapes 0 et 1 sur le Tracker. Livrer la boucle micro → mémoire → haut-parleur, ses mesures et le diff. Laisser la radio APRS fonctionner comme aujourd’hui. Le choix du codec vient après cette vérification.

## Répartition du travail

| Qui | Responsabilité | Résultat attendu à chaque étape |
|---|---|---|
| Fabrice F4MLV | Choisir le matériel, le site, le canal d’essai et les compromis entre qualité, portée et disponibilité APRS | Écoute comparative et décision de terrain |
| Codex | Analyser le code, calculer les budgets, proposer les interfaces et les essais, relire les changements et interpréter les traces | Recommandation argumentée pour l’étape suivante |
| Claude Opus | Coder dans le dépôt concerné, compiler, tester et instrumenter | Diff ciblé, versions, commandes, mesures et limites des essais |

Dans ce document, « Claude » désigne le développeur et « Opus » le codec audio. Les étapes 0 à 3 concernent le Tracker. L’étape 4 introduit le firmware relais. L’adaptation par RXT arrive ensuite.

## 0. Établir la référence

- Travailler dans `LoRa_APRS_Tracker`, sur la branche dédiée `feature/phonie-tdeck`. La référence technique est `c8835d6` de `experiment/lacf-3-raster`. Vérifier la branche et les changements locaux avant de commencer. Cible PlatformIO `ttgo_t_deck_plus_433`.
- Relever les versions de l’outil et des dépendances, compiler le témoin avec `pio run -e ttgo_t_deck_plus_433`. Activer la phonie par une option de compilation désactivée par défaut. Comparer les builds avec et sans l’option. Préserver les autres variantes.
- Refaire les relevés mémoire au repos, carte raster ouverte, puis après fermeture. Mesurer aussi le plus grand bloc interne allouable et la mémoire DMA disponible.

| Ressource | Point de départ vérifié | Conséquence |
|---|---|---|
| Application | [Binaire de développement](../firmware/devel/firmware.bin) de 2 992 224 octets dans [8 388 608 octets](../../partitions_tdeck_16MB.csv) | 5 396 384 octets libres, soit 5,15 Mio |
| PSRAM | 1 968 Kio libres après allocation de la carte | Placer les gros tampons hors de la RAM interne |
| RAM interne | 102 203 à 102 787 octets libres avant ouverture de la carte, plus grand bloc de 31 744 octets | Surveiller les allocations contiguës, piles et DMA |
| CPU | 240 MHz au démarrage et carte active, 80 MHz en régime normal et à l’extinction de la carte en mode éco | Maintenir 240 MHz tant que l’audio ou la carte le demande |

Les mesures de RAM viennent du [banc du 15 décembre, section T‑Deck physique](https://github.com/moricef/LoRa_APRS_iGate/blob/efad266b40ded5ed1679c92e8114a0a13f1af3b1/docs/tests/2026-12-15/LACF_3_RF_fr.md#t-deck-physique), build `7af28164`. Le binaire de développement publié intègre `7857d98d`. Mesurer les deux configurations sur le même matériel avant de conclure sur le coût de la phonie.

## 1. Entendre sa propre voix sans émission radio de phonie

1. Initialiser l’ES7210 sur le bus I²C partagé avec le tactile et le clavier. Vérifier la révision de carte et le canal actif. Le [brochage LILYGO](https://wiki.lilygo.cc/products/t-deck-series/t-deck-plus/) indique MCLK 48, LRCK 21, SCK 47 et DIN 14. Le [fichier de la variante](../../variants/ttgo_t_deck_plus_433/board_pinout.h) prévoit I²S1 à 16 kHz pour le micro et I²S0 pour le haut-parleur.
2. Enregistrer trois secondes en PCM mono signé, 16 bits, 16 kHz, soit 96 000 octets en PSRAM après sélection du canal. Relire au relâchement d’une touche dédiée. Éviter GPIO0 signalé par LILYGO et conserver la fonction de `Config.ptt`, une sortie de commande d’émetteur externe.
3. Partager la sortie avec les bips. [notification_utils.cpp](../../src/notification_utils.cpp) installe déjà une sortie à 44,1 kHz avec écriture bloquante. Gérer explicitement la fréquence de lecture et la restitution des notifications. Utiliser des blocs bornés et éviter les attentes audio dans la boucle principale.
4. Coordonner les changements de fréquence CPU avec [la carte](../../src/map/ui_map_manager.cpp), [sa fermeture](../../src/map/map_input.cpp) et [le mode éco](../../src/lvgl_ui.cpp). Tester une extinction de l’écran en pleine capture et une fin de lecture carte ouverte.

**Critère de passage proposé** — Vingt cycles, dont dix avec la carte active. Voix intelligible à vitesse normale, aucun redémarrage, aucun débordement audio, aucune baisse continue de mémoire libre après stabilisation. Vérifier également clavier, bips, carte, balise et réception APRS. Si le matériel manque, distinguer la compilation réussie des essais physiques restant à faire.

## 2. Comparer les codecs en local

Rejouer les mêmes phrases, avec du silence et du bruit de fond. Commencer par Opus mono à débit constant de 12 et 16 kbit/s. Comparer avec Codec2 à 3 200 et 1 600 bit/s en rééchantillonnant à 8 kHz avec filtrage. Vérifier les tailles réelles via l’API du codec.

Mesurer séparément le temps d’encodage et de décodage, médiane, 95e centile et maximum, puis les minima de mémoire, la taille du binaire et les interruptions audio avec la carte active. Simuler la perte d’un, deux puis trois paquets consécutifs. Conserver un profil qui tient sa cadence sans accumulation et dont la parole reste compréhensible. [Opus, RFC 6716](https://www.rfc-editor.org/rfc/rfc6716.html#section-2.1) · [Codec2, modes et tailles de blocs](https://github.com/drowe67/codec2/blob/main/src/codec2.c).

## 3. Établir un QSO direct à profil fixe

**Premier essai proposé** — Deux T‑Deck réglés manuellement sur un canal d’essai convenu, SF5, BW 500 kHz, CR 4/7, Opus 12 kbit/s, 40 ms par paquet. Passer ensuite à 16 kbit/s pour l’écoute comparative.

- Définir une enveloppe expérimentale distincte du texte `3C FF 01`, du natif `02` et de LACF 3 `03`. Laisser `04` hors de cet essai, déjà proposé pour AX.25. Documenter le format de banc et les vecteurs avant de choisir un identifiant public.
- Prévoir ouverture, audio numéroté, fin et expiration après silence radio. Identifier la source, le destinataire ou groupe, le relais éventuel, la session et le profil. Distinguer une fin de parole perdue d’une session encore active. Maintenir les données vocales hors des décodeurs APRS, de TNC2 et d’APRS-IS.
- Dans [lora_utils.cpp](../../src/lora_utils.cpp), traiter les octets reçus avant `payloadToText()`. Limiter les sections critiques sur le SPI partagé avec la SD et l’écran. Mesurer de bout en bout le délai de `radio.transmit()`, la remise en RX et la gigue. Prévoir un petit tampon de lecture, écarter les doublons et les paquets trop tardifs. Éviter les réémissions de voix périmée.
- Un seul SX1262 écoute un seul profil à la fois. Afficher l’indisponibilité APRS pendant le QSO, suspendre les émissions APRS concurrentes et restaurer le profil complet et la réception après fin, abandon ou expiration. Vérifier que les messages en attente ne partent pas sur le canal voix.

**Critère de passage proposé** — Dix prises de parole dans chaque sens, puis cinq minutes de flux au banc. Mesurer le retard bouche → haut-parleur, les pertes totales et consécutives, le premier et le dernier mot. Couper un poste sans trame de fin et constater le retour autonome de l’autre en APRS, puis vérifier une balise et un échange de message avec ACK.

## 4. Ajouter un relais sur la même fréquence

Travailler ensuite dans `LoRa_APRS_iGate-lacf`, branche `experiment/lacf-3-dev2`, référence `efad266`. Prévoir un relais de banc compatible SF5. Un relais équipé d’un seul modem basculé en voix ne reçoit plus le trafic APRS habituel. Pour maintenir ce service en permanence, étudier un second poste et vérifier la désensibilisation du récepteur voisin lors des émissions.

Le relais vérifie l’enveloppe, la session et le numéro de séquence, puis recopie la voix comprimée une seule fois sans la décoder. Pour le premier essai, un seul relais désigné, un seul locuteur, aucun chaînage. Mesurer la fin de RX, le départ et la fin de TX, puis le retour effectif en RX avant le paquet suivant.

### Budget radio à respecter

Calculs pour BW 500 kHz, CR 4/7, préambule programmé de 12 symboles, en-tête LoRa explicite, CRC radio actif, sans LDRO. **Les 8 octets ajoutés à la voix sont une hypothèse de calcul** incluant tout l’en-tête applicatif du paquet audio. Les trames d’ouverture et de fin sont comptées séparément lors des essais.

| SF | Codec en bit/s | Voix par paquet | Octets radio utiles | Temps d’antenne direct | Occupation avec relais | Temps restant par période |
|---|---|---:|---:|---:|---:|---:|
| 5 | Opus 16 000 | 40 ms | 88 | 17,81 ms | 89,0 % | 4,38 ms |
| 5 | Opus 12 000 | 40 ms | 68 | 14,22 ms | 71,1 % | 11,55 ms |
| 6 | Opus 8 000 | 40 ms | 48 | 18,59 ms | 93,0 % | 2,82 ms |
| 6 | Codec2 3 200 | 40 ms | 24 | 11,42 ms | 57,1 % | 17,15 ms |
| 7 | Codec2 3 200 | 40 ms | 24 | 20,54 ms | 102,7 % | −1,09 ms |
| 7 | Codec2 3 200 | 80 ms | 40 | 27,71 ms | 69,3 % | 24,58 ms |
| 7 | Codec2 1 600 | 80 ms | 24 | 20,54 ms | 51,4 % | 38,91 ms |
| 8 | Codec2 1 600 | 40 ms | 16 | 30,34 ms | 151,7 % | −20,67 ms |
| 8 | Codec2 1 600 | 80 ms | 24 | 37,50 ms | 93,8 % | 4,99 ms |

Pour une période T et deux paquets identiques, la réserve vaut T − 2 × temps d’antenne. Elle doit encore absorber commutations, traitement, accès SPI et garde. Recalculer avec les tailles définitives et la formule propre aux SF5/6 du [SX1262, § 6.1.4](https://cdn.sparkfun.com/assets/6/b/5/1/4/SX1262_datasheet.pdf#page=41). Une réserve négative exclut le relais continu à cette cadence. Une réserve positive reste à vérifier au banc.

**Ordre proposé** — SF5/Opus 12 000, puis SF6/Codec2 3 200 et SF7/Codec2 1 600 sur 80 ms pour la portée. Comparer ensuite SF7/Codec2 3 200 sur 80 ms. Doubler la durée ajoute 40 ms de collecte et double le trou sonore en cas de perte. Ne retenir un profil qu’après mesure des délais et vérification de l’absence de dérive des files sur les deux sauts.

## 5. Utiliser RXT pour conseiller le profil

1. **Observer en mode APRS.** Corréler une balise du Tracker avec sa copie répétée. Extraire uniquement le tuple RXT du relais qui a reçu directement cette balise. Une mesure faite par un deuxième relais caractérise le saut entre relais. Le RSSI local du T‑Deck à la réception de la copie caractérise le retour.
2. **Conserver les octets utiles.** En texte, `payloadToText()` s’arrête au premier octet nul et perd l’extension cachée `00 01`. L’extraire avant la conversion, avec validation du chemin et de l’empreinte selon [RXT v2](https://github.com/moricef/LoRa_APRS_iGate/blob/efad266b40ded5ed1679c92e8114a0a13f1af3b1/docs/RXT_V2_fr.md). En natif et LACF, exploiter l’indice dans le chemin avant l’export texte. [Le décodeur LACF actuel](../../lib/native_aprs/src/lacf_frame.cpp) omet les tuples incomplets. Rejeter les attributions ambiguës, mesures absentes, saturées ou périmées.
3. **Conseiller.** Conserver plusieurs observations récentes par relais, fréquence, profil et puissance. Comparer RSSI et seuils étalonnés en tenant compte du bruit et de la bande passante. Le SNR d’une balise SF12/BW125 ne suffit pas à prévoir le taux de pertes en SF5/BW500. En l’absence de données fiables, afficher « liaison à tester ». Éviter les bascules répétées près d’un seuil.
4. **Confirmer.** Une balise de A reçue par R renseigne sur A → R. Pour joindre B via R, vérifier aussi R → B et les sens de retour pour le QSO. Convenir sur un profil commun des capacités, du profil d’essai, de l’instant de bascule et du délai de retour. Exiger une confirmation des participants et tester de courts paquets dans le profil cible. En cas d’échec, revenir au rendez-vous commun. Garder le profil fixe pendant chaque prise de parole.
5. **Tester les échecs.** Balise non répétée, mauvais relais, ancien écho, accusé perdu, station incompatible, relais occupé, désaccord de profil et disparition d’un participant. Aucune annonce de capacités voix n’est définie à ce stade dans LACF. Reporter toute extension publique jusqu’aux résultats de ces essais.

## 6. Valider en Ariège

Commencer à vue du relais, puis essayer un trajet partiellement masqué et un fond de vallée. Refaire le même parcours avec les différents profils, à l’arrêt puis en mobilité. Retenir la proportion de phrases comprises, les rafales de pertes, la latence et la disponibilité APRS après retour. Les 30 à 50 km évoqués en terrain dégagé restent une hypothèse. Le [calcul en espace libre de l’UIT](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.525-5-202411-I%21%21PDF-E.pdf) ne décrit pas le masquage par une crête.

Distinguer puissance configurée, commande transmise à la puce et puissance mesurée. Dans le Tracker examiné, la branche SX1262 du T‑Deck ajoute 2 dB et plafonne à 22 dBm. Conserver le matériel, les antennes, les deux sens de liaison et le profil exact avec chaque résultat.

**Retour attendu de Claude à Codex** — Étape, commit de départ, diff, commande de compilation, carte, paramètres, mesure avant/après, défaut reproductible éventuel et traces utiles. Codex confronte les résultats au budget, indique les hypothèses invalidées et propose la suite à Fabrice.
