# sae3-2

* * ** Projet SAE3-2 Robot auto-équilibré ** * *

Cette SAE porte sur un robot Trumbller auto-équilibré. Le système repose sur un microcontrôleur (ATmega328P),
Un capteur MPU6050 et une boucle de régulation à 5 ms.  
Pour le jalon 1 (Trumbller_code_J1), nous réalisons la remise en service documentée du robot. Ce travail comprend l'inventaire,
les essais d'origine, les mesures sur la chaîne de puissance et de commande, ainsi que l'épuration du code
Tout en maintenant l'équilibre statique pendant au moins 60 secondes sans chute selon l'exigence EX1.  
Pour la première partie du jalon 2 (Trumbller_code_J2), nous intégrons le redressement autonome depuis la position couché sur le dos. Après
un ordre, le robot se met debout sans aide mécanique en 15 secondes maximum et en 3 tentatives maximum selon
L'excigence EX2, puis reviens en mode équilibre.  
Dans la seconde partie du jalon 2 (Trumbller_code_J2_sans_kalman), nous devons valider les mêmes contraintes,
Mais cette fois-ci sans le filtre Kalman, mais avec un filtre choisi de notre choix.


**Procédure de téléversement sur Arduino**  
1- Cliquer sur le bouton "<> Code"  
2- Appuyer sur "Download ZIP"  
3- Extraire tout le dossier  
4- Sélectionner tout les fichier du dossier et ouvrer le document "Trimbller.ino"  
5- Téléverser le programme dans votre robot  
