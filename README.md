# vp44-explorer-2

Remplace DDE 3.0 car to a Arduino uno board for controle engine M47 bmw 320D 100kw ( phase 1 ) . Mecanique injectors.

You can test if your the problème from BMW car or VP44 Bosch pompe.

-1x Seeduino v4.2 or Arduino uno for exemple     60 €
-1x Modul bus CAN MCP2515 with SPI TJA1050      10 €
-2X 10K ohms potentiomètre                        5 €
-1X switch security off injection pressure        5 €
-2X leds for status ingnition                     5 €
-10x +- résistors                                 5 €
                                           total 90 €
IDE software arduino encoding with mcp_can.h bibiliotheque
https://www.youtube.com/watch?v=l48u3C6O8pg

Enjoy


ps : If you wand remplace PSG5( electronic board  on VP44 ) , use Project from VP44 explorer Greatwrk =>  
https://github.com/Greatwrk/VP44_ECM_cummins_project

Last changes 23 12 2026 :

•	Passage à un régulateur PI (qi + 0.4 * e) : Sur un moteur diesel au ralenti, la quantité nécessaire varie selon la température d'huile, la charge de l'alternateur ou de la direction assistée. Avec un terme intégral (qi), si le moteur tourne encore trop vite au-dessus de la consigne (e < 0), qi baisse progressivement de 200 vers 100 ou 50 jusqu'à ce que le régime se stabilise exactement sur rpmCible sans avoir besoin de toucher à la coupure de sécurité.
•	Verrouillage de Q_DEMARRAGE après 700 tr/min jusqu'à l'arrêt complet : Indispensable sur moteur réel. Sans ce verrou, si le moteur chute brièvement à 500 tr/min lors d'un lâcher d'embrayage, réinjecter d'un coup 1174 (quantité de démarrage à froid) provoquerait un à-coup violent. Le réarmer uniquement quand rpmMoteurReel == 0 reproduit le comportement d'un vrai calculateur.
•	Marge de coupure portée à +700 tr/min : Une coupure de sécurité ne doit jamais être atteinte en fonctionnement normal ; à cible + 700 (soit 1550 tr/min au ralenti), le régulateur PI a tout l'espace nécessaire pour ramener le débit à 0 en douceur avant d'atteindre le coupe-circuit.
•	Cadence fixe de 20 ms pour le calcul PI (if (millis() - tPI >= 20)) : Cela garantit que le gain intégral (0.004f) ne dépend pas de la vitesse d'exécution de la boucle loop(), mais uniquement du temps réel (0,2 unité/s par tr/min d'erreur, soit environ 20 unités par seconde pour 100 tr/min d'erreur — un réglage doux et sans risque d'instabilité).
2. Une seule nuance à anticiper lors du premier essai moteur
•	Transition démarrage (Q = 1174) → ralenti (qi = 200 + 0.4 * e) à 700 tr/min :
o	Au moment précis où le moteur franchit 700 tr/min pour une cible de 850 tr/min (e = +150), le calcul donne q = 200 + (0.4 × 150) = 260.
o	Si le moteur est très froid (6 °C comme sur votre banc), 260 peut être un peu juste au premier lancement par rapport aux 364 observés sur votre voiture chaude, mais le terme intégral qi va automatiquement faire remonter q en 1 à 2 secondes pour atteindre les 850 tr/min.


Voici le tableau récapitulatif complet et vérifié de toutes les trames et de chaque octet échangés sur le bus CAN (500 kbps) entre le calculateur moteur DDE 3.0 (ou votre contrôleur Arduino) et la pompe Bosch VP44 (PSG5), aussi bien pour la version Boîte Manuelle (0 470 504 005 / 004) que pour la version Boîte Automatique (0 470 504 020).

1. Vue d'ensemble des identifiants CAN et sens de circulation


ID CAN	                Direction	          Cadence              	Rôle sur le bus
0x100	DDE 3.0 \(\rightarrow \) VP44	20 ms	Trame principale de commande : quantité de carburant, calage (avance/retard) et régime moteur.
0x112	VP44 \(\rightarrow \) DDE 3.0	~33 ms (60 ms max)	Trame principale de retour pompe : état/défauts PSG5, quantité réelle, régime pompe et température carburant.
0x700	DDE 3.0 \(\rightarrow \) VP44	20 ms (au réveil)	Initialisation / synchronisation : envoyée tant que la pompe émet 0x712 ou n'a pas encore répondu sur 0x112.
0x712	VP44 \(\rightarrow \) DDE 3.0	À la mise sous tension	Réveil / demande de synchro (A8 00 00 00 00 00 00 00) : s'arrête dès que 0x700 est reçu.
0x316	DDE 3.0 \(\rightarrow \) VP44	20 ms	Trame environnement moteur DDE 3.0 : état injection (0x10) + régime moteur simulé.
0x329	DDE 3.0 \(\rightarrow \) VP44	20 ms	Trame présence calculateur DDE 3.0 (40 76 FF 00 00 0B 00 00).

1. Vue d'ensemble des identifiants CAN et sens de circulationExporter vers Sheets

2. Détail octet par octet : DDE 3.0 \(\rightarrow \) VP44 (0x100)


A. Pompe Boîte Manuelle — Format A (0 470 504 005 / 004)


Octet	        Nom du paramètre	            Format / Encodage	            Valeurs vérifiées sur véhicule et banc
Octet 0	Quantité carburant (LSB)	uint16_t Little Endian (Oct0 + Oct1 << 8)	0x0000 (0) = coupure / arrêt
0x016C (364) = ralenti nominal
0x02F0 (752) = pleine charge régulée
0x0496 (1174) = quantité de démarrage
Octet 1	Quantité carburant (MSB)	(suite de l'octet 0)	(voir ci-dessus)
Octet 2	Réservé / inutilisé	Fixe	0x00
Octet 3	Réservé / inutilisé	Fixe	0x00
Octet 4	Consigne calage (LSB)	int16_t Little Endian (° × 100)
(valeur basse = plus d'avance ; valeur haute = plus de retard)	0x0258 (6,00°) = forte avance (haut régime)
0x04B0 (12,00°) = avance démarrage
0x09BC (24,92°) = contact mis à l'arrêt
0xFD55 (-6,83°) = coupure arrêt d'urgence (STOP)
Octet 5	Consigne calage (MSB)	(suite de l'octet 4)	(voir ci-dessus)
Octet 6	Régime moteur × 4 (LSB)	uint16_t Little Endian (RPM moteur × 4)	0x0000 = 0 tr/min à l'arrêt
Ex. 850 tr/min moteur \(\rightarrow \) 3400 (0x0D48 \(\rightarrow \) 48 0D)
Octet 7	Régime moteur × 4 (MSB)	(suite de l'octet 6)	(voir ci-dessus)

A. Pompe Boîte Manuelle — Format A (0 470 504 005 / 004)Exporter vers Sheets

B. Pompe Boîte Automatique — Format B (0 470 504 020)


Octet            	Nom du paramètre	              Format / Encodage	            Valeurs vérifiées sur véhicule et banc
Octet 0	Quantité carburant (LSB)	uint16_t Little Endian (Oct0 + Oct1 << 8)	Identique au Format A (0 = arrêt, 270–365 = ralenti, 752 = max, 1174 = démarrage)
Octet 1	Quantité carburant (MSB)	(suite de l'octet 0)	(voir ci-dessus)
Octet 2	Réservé / inutilisé	Fixe	0x00
Octet 3	Réservé / inutilisé	Fixe	0x00
Octet 4	Séparateur / octet fixe	Fixe	0x00
Octet 5	Consigne calage (LSB)	int16_t Little Endian (° × 100)
(décalé d'un octet vers la droite par rapport au Format A)	Identique au Format A (0x09BC à l'arrêt, 0xFD55 en STOP, 0x0258..0x0898 en rotation)
Octet 6	Consigne calage (MSB)	(suite de l'octet 5)	(voir ci-dessus)
Octet 7	Régime moteur / 32	uint8_t (RPM moteur ÷ 32, plafonné à 254)	0x00 = arrêt
Ex. 850 tr/min \(\rightarrow \) 26 (0x1A) ; 1300 tr/min \(\rightarrow \) 40 (0x28)

B. Pompe Boîte Automatique — Format B (0 470 504 020)Exporter vers Sheets

3. Détail octet par octet : VP44 \(\rightarrow \) DDE 3.0 (0x112)


A. Pompe Boîte Manuelle — Format A (0 470 504 005 / 004)


Octet            	Nom du paramètre            	Format / Encodage	            Signification et valeurs observées
Octet 0	En-tête / type de trame	uint8_t	0x0C à l'arrêt (contact mis) ; 0x04 ou 0x06 en rotation
Octet 1	Drapeaux d'état PSG5	Champ de bits (uint8_t)	0x00 = prêt à l'arrêt (aucun défaut)
0x02 = injection active normale
0x10 / 0x12 = état nominal en rotation
0x20 = consigne quantité nulle reçue en rotation
0x04 (0x34) = bit levé en fin de séquence (à confirmer)
0x80 = défaut interne / écart régulation ou avance
Octet 2	Retour quantité injectée	uint8_t	Suit la quantité mesurée par l'électrovanne de dosage (0x00 à 0xFA)
Octet 3	Compteur cyclique cylindre	uint8_t (bits hauts 0x00, 0x20, 0x40, 0x60)	Incrémente à chaque injection (00 \(\rightarrow \) 20 \(\rightarrow \) 40 \(\rightarrow \) 60)
Octet 4	Régime pompe × 4 (LSB)	uint16_t Little Endian (RPM pompe × 4)	RPM pompe = (Oct4 + (Oct5 << 8)) ÷ 4
RPM moteur = RPM pompe × 2
Octet 5	Régime pompe × 4 (MSB)	(suite de l'octet 4)	(voir ci-dessus)
Octet 6	Température carburant (LSB)	uint16_t Little Endian ((°C + 40) × 100)	T (°C) = ((Oct6 + (Oct7 << 8)) ÷ 100) - 40
Octet 7	Température carburant (MSB)	(suite de l'octet 6)	Toujours != 0x00 (sert à détecter automatiquement une pompe Manuelle)

A. Pompe Boîte Manuelle — Format A (0 470 504 005 / 004)Exporter vers Sheets

B. Pompe Boîte Automatique — Format B (0 470 504 020)


Octet	          Nom du paramètre          	Format / Encodage	          Signification et valeurs observées
Octet 0	En-tête / type de trame	uint8_t	0x04 constant
Octet 1	Drapeaux d'état PSG5	Champ de bits (uint8_t)	0x00 = prêt / nominal en rotation
0x10 = montée en régime / lancement
0x20 = consigne Q = 0 reçue en rotation
0x30 / 0x34 = fin de séquence / coupure débit
0x80 = défaut interne PSG5 (écart avance ou plausibilité)
Octet 2	Régime pompe × 16 (LSB)	uint16_t Little Endian (RPM pompe × 16)	RPM pompe = (Oct2 + (Oct3 << 8)) ÷ 16
RPM moteur = RPM pompe × 2
Octet 3	Régime pompe × 16 (MSB)	(suite de l'octet 2)	(voir ci-dessus)
Octet 4	Réservé / statut	uint8_t	0x00
Octet 5	Compteur cyclique cylindre	uint8_t	Alterne par cycles de 4 injections (0x40, 0x48, 0x50, 0x58 puis 0x80, 0x88, 0x90, 0x98)
Octet 6	Température carburant	uint8_t (°C + 60)	T (°C) = Oct6 - 60 (ex. 0x42 = 66 \(\rightarrow \) 6,0 °C ; 0x4E = 78 \(\rightarrow \) 18,0 °C)
Octet 7	Signature fin de trame	Fixe	Toujours 0x00 (sert à détecter automatiquement une pompe Automatique)

B. Pompe Boîte Automatique — Format B (0 470 504 020)Exporter vers Sheets

4. Trames auxiliaires DDE 3.0 \(\leftrightarrow \) VP44 (0x700, 0x712, 0x316, 0x329)


ID CAN	Direction	Octets (0 à 7)	Détail
0x712	VP44 \(\rightarrow \) DDE 3.0	A8 00 00 00 00 00 00 00	Émis par la pompe tant qu'elle attend la trame d'initialisation 0x700.
0x700	DDE 3.0 \(\rightarrow \) VP44	56 F9 20 00 00 00 00 00	Réponse du calculateur toutes les 20 ms qui fait taire 0x712 (SILENCE).
0x316	DDE 3.0 \(\rightarrow \) VP44	27 [Oct1] [Oct2] [Oct3] 02 00 00 00	Octet 1 : 0x00 (arrêt) / 0x10 (injection active).
Octets 2–3 : uint16_t Little Endian = (RPM moteur simulé × 64) ÷ 10.
0x329	DDE 3.0 \(\rightarrow \) VP44	40 76 FF 00 00 0B 00 00	Trame fixe de présence DDE 3.0 toutes les 20 ms.



