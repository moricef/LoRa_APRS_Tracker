# Émission LoRa non bloquante sur T-Deck

## Origine des délais

Historique examiné jusqu'à `c8835d69`, point de départ de la branche.
`git rev-list --count c8835d69` donne 1 888 commits. Le premier est
`af12cb81` du 29 mai 2023 (`git log --reverse --oneline c8835d69 | head`).
Pour retrouver les moments où une attente a changé de fichier, utiliser par exemple
`git log -G 'delay\(3000\)|sendStartTelemetry' c8835d69 -- src/station_utils.cpp src/telemetry_utils.cpp`.

| Attente | Raison et traces dans Git | Traitement |
|---|---|---|
| Temps d'antenne | `git show 60dfc6b5 58284e3d a9c74f7f -- src` montre le passage de `LoRa.endPacket()` à `radio.transmit()`. `git show 40431562 -- src/lora_utils.cpp` distingue les interruptions RX et TX. | RadioLib lance la trame. La boucle traite la fin sur interruption. |
| PTT avant et après émission | `git show 6c8c3533 -- README.md src/lora_utils.cpp` indique explicitement la commande d'un amplificateur externe. Ces délais existaient avant RadioLib. | Conserver la polarité et les deux durées configurées. Le PTT reste actif entre les deux trames du format double. |
| Répétition aléatoire | `git show c16a6e38 -- src/LoRa_APRS_Tracker.cpp` et `git show -s 49df9587` indiquent la réduction des collisions. | Garder `random(100, 500)`, soit 100 à 499 ms, avant le PTT. |
| Répétition fixe | `git show 82862b18 39db1a57 -- src/msg_utils.cpp` montre les 500 ms avant retransmission dès novembre 2023. Le choix de 500 ms n'est pas expliqué. | Garder les 500 ms du second chemin de répétition. |
| Télémétrie | `git show c4389284 dc9b4e78 -- src/station_utils.cpp src/telemetry_utils.cpp` montre les trois pauses dès septembre 2024, puis leur déplacement en juin 2025. Les commits ne justifient pas la valeur de 3 s. | Attendre 3 s après chaque fin d'envoi de EQNS, UNIT et PARM, y compris avant la balise. La réception fonctionne entre les envois. |
| Messages et accusés | `git show 2f725541 9f691f12 bcbf7e17 -- src/msg_utils.cpp` montre les temporisations de file et de relance. | Garder les seuils existants. Recaler les compteurs d'envoi et de relance sur la fin du paquet. |
| Extinction | `git show 33f3a9db c6def4e9 -- src/station_utils.cpp src/power_utils.cpp` montre les 3 s après la balise de batterie faible, ensuite généralisées à l'arrêt. `git show 624a9fc5 -- src/power_utils.cpp` porte la pause finale avant sommeil profond de 100 à 500 ms. | Vider la file avant toute coupure ou tout redémarrage. Conserver les deux délais d'extinction. |
| Verrou SPI | `git show -s 062f684d` documente la concurrence entre SD et radio pendant le rendu de la carte. | Protéger les transactions SPI. Libérer le bus pendant le temps d'antenne. |
| BUSY en réception | `git show 4e6302d0 -- src/lora_utils.cpp` documente une course en réception continue sur SX1262. Les 500 ms constituent une garde en cas de BUSY inattendu. | Garder la réception unique et vérifier BUSY aux tours suivants sans conserver le verrou. |
| Écran atténué | `git show -s ece9af23` explique les 50 ms pour économiser la batterie et le tampon GPS de 1 024 octets. | Suspendre cette pause quand la file TX est occupée. |

## Fonctionnement et limites

La file accepte huit paquets, envoi courant compris. Un paquet double utilise une
seule place. Les données binaires de répétition sont encodées pendant que la
trame reçue est encore disponible. La file principale reste dans `loop()`.
L'interruption signale un événement. Seul le service radio lit le bit TX_DONE,
termine l'émission et réarme la réception. Le bip TX facultatif utilise une
tâche audio temporaire. Voir `include/lora_tx_queue.h` et `src/lora_utils.cpp`.

La garde choisie pour chaque trame est le temps d'antenne arrondi à la
milliseconde supérieure, augmenté de 50 % et de 250 ms. Elle commence au
retour de `startTransmit()`. Si DIO ne signale rien, le service vérifie TX_DONE
à l'échéance. Un TX_DONE présent confirme l'envoi. Sinon, le service déclare
un échec et abandonne la seconde trame éventuelle. Il journalise l'incident
dans le journal système si la SD est disponible. La garde ne couvre pas un
blocage interne de RadioLib avant le retour de `startTransmit()`.

Si la file est pleine, BLE, les messages et les balises attendent de la place
dans leurs chemins respectifs. Une répétition sans place est abandonnée avec
un avertissement sur la console. L'annonce de capacités LACF et la statistique
TX sont validées après succès de l'envoi complet.

## Vérification

Depuis la racine du dépôt, ces commandes testent la file avec une horloge et
une radio simulées, puis le codec LACF sur PC.

```sh
g++ -std=c++17 -Wall -Wextra -Werror -Iinclude test/lora_tx_host/test.cpp -o /tmp/check-lora-tx
/tmp/check-lora-tx
sh test/lacf_host/run.sh
```

Sur T-Deck, vérifier avec un second récepteur les formats texte, natif,
double et LACF. Pendant une balise longue, contrôler le défilement de la
carte, le clavier et les positions GPS. Vérifier la réception après TX, les
intervalles de télémétrie, puis demander un changement de profil et un
redémarrage pendant deux émissions en file. La dernière trame doit finir
avant le redémarrage. Les essais PC ne mesurent pas la latence du matériel.
