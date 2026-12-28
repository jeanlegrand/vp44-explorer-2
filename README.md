#VP44-EXPLORER-2

Remplace DDE 3.0 car to a Arduino uno board. + Android APK application Com serial or Bluetooth for control emergency stop . Bon pour moi tester es pompes que je répare sur mon banc de test . 
For Engines : 
BMW 320d (1998–2001) : moteur 2.0 L M47D20, turbo — 100 kW (136 ch), couple 280 N·m. Automatique Gear or Manual⁠
BMW 318d (2001–2003) : moteur 2.0 L M47D20, 85 kW (115 ch), couple 265 N·m. Only Manual Gear
I faut couper le fil électrique mauve qui donne 12VDC sur la pin 5 de la VP44 pour pas désactivé a pompe .
Déconnecter le calculateur edc 15m pour ne pas avoir de conflit de can bus can venant du dde 3.0 et en meme temps du seedouino v4.2 .  Avec ou sans le RPM venant du calculateur , pas d'importance .
-1x Seeduino v4.2 or Arduino uno for exemple     60 €
-1x Modul bus CAN MCP2515 with SPI TJA1050      10 €
-2X 10K ohms potentiomètre                        5 €
-1X switch security off injection pressure        5 €
-2X leds for status ingnition                     5 €
-10x +- résistors                                 5 €
                                           total 90 €

A. Pompe Boîte Manuelle — Format A (0 470 504 005 / 004)  (échange : 0 986 444 004 ) et 0 470 504 004	0 986 444 003
A+ ( automatique detection type of VP44 ) Bosch 0 470 504 025 (échange : 0 986 444 035)  BMW OE : 13 51 7 787 513 / 515
B. Pompe Boîte Automatique — Format B (0 470 504 020)  (échange : 0 986 444 019 )

le 0986 est toujours le numéro inférieur au 0470 (005→004, 004→003, 020→019).

IDE software arduino encoding with mcp_can.h bibiliotheque
https://www.youtube.com/watch?v=l48u3C6O8pg

Enjoy

ps 1: je remplace des VP44 sur bmw, audi, saab, opel, tracteur MF , Class ... depuis 10 ans , Si tu veux que je repare et instal ta pompe en Belgique, France ou Lux , appel moi .

ps 2 : If you wand remplace PSG5( electronic board  on VP44 ) , use Project from VP44 explorer Greatwrk =>  
https://github.com/Greatwrk/VP44_ECM_cummins_project

Last changes 26 12 2026 :
•	Add 318D Manual gearbox type. Bosch 0 470 504 025 (échange : 0 986 444 035)  BMW OE : 13 51 7 787 513 / 515
•	Passage à un régulateur PI (qi + 0.4 * e) : Sur un moteur diesel au ralenti, la quantité nécessaire varie selon la température d'huile, la charge de l'alternateur ou de la direction assistée. Avec un terme intégral (qi), si le moteur tourne encore trop vite au-dessus de la consigne (e < 0), qi baisse progressivement de 200 vers 100 ou 50 jusqu'à ce que le régime se stabilise exactement sur rpmCible sans avoir besoin de toucher à la coupure de sécurité.
•	Verrouillage de Q_DEMARRAGE après 700 tr/min jusqu'à l'arrêt complet : Indispensable sur moteur réel. Sans ce verrou, si le moteur chute brièvement à 500 tr/min lors d'un lâcher d'embrayage, réinjecter d'un coup 1174 (quantité de démarrage à froid) provoquerait un à-coup violent. Le réarmer uniquement quand rpmMoteurReel == 0 reproduit le comportement d'un vrai calculateur.
•	Marge de coupure portée à +700 tr/min : Une coupure de sécurité ne doit jamais être atteinte en fonctionnement normal ; à cible + 700 (soit 1550 tr/min au ralenti), le régulateur PI a tout l'espace nécessaire pour ramener le débit à 0 en douceur avant d'atteindre le coupe-circuit.
•	Cadence fixe de 20 ms pour le calcul PI (if (millis() - tPI >= 20)) : Cela garantit que le gain intégral (0.004f) ne dépend pas de la vitesse d'exécution de la boucle loop(), mais uniquement du temps réel (0,2 unité/s par tr/min d'erreur, soit environ 20 unités par seconde pour 100 tr/min d'erreur — un réglage doux et sans risque d'instabilité).
2. Une seule nuance à anticiper lors du premier essai moteur
•	Transition démarrage (Q = 1174) → ralenti (qi = 200 + 0.4 * e) à 700 tr/min :
o	Au moment précis où le moteur franchit 700 tr/min pour une cible de 850 tr/min (e = +150), le calcul donne q = 200 + (0.4 × 150) = 260.
o	Si le moteur est très froid (6 °C comme sur votre banc), 260 peut être un peu juste au premier lancement par rapport aux 364 observés sur votre voiture chaude, mais le terme intégral qi va automatiquement faire remonter q en 1 à 2 secondes pour atteindre les 850 tr/min.
