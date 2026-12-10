# Intégration du guide intelligent dans two_wheeled_robot

## Contenu
Fichiers du robot SolidWorks : meshes/guide_robot/*.STL ; URDF original adapté : urdf/guide_intelligent.urdf ; lancements dédiés dans launch/.

## Installation dans ROS 2 Humble + Gazebo Classic
1. Décompresser `two_wheeled_robot-main.zip` dans le dossier `~/robot_ws/src/`.
2. Décompresser `guide_robot_overlay.zip` dans le **même dossier** `~/robot_ws/src/`. Les fichiers sont ajoutés au projet existant et ne suppriment pas les autres simulations.
3. `cd ~/robot_ws && colcon build --symlink-install --packages-select two_wheeled_robot`
4. `source /opt/ros/humble/setup.bash && source ~/robot_ws/install/setup.bash`
5. `ros2 launch two_wheeled_robot guide_intelligent_gazebo.launch.py`
6. Dans un autre terminal ROS sourcé : `ros2 topic echo /odom --once`, `ros2 topic echo /scan --once`.
7. Publier une vitesse courte (le robot doit avancer selon +X) : `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}"` ; pour une observation continue, utiliser un publisher répétitif et l'arrêter ensuite.

Pour voir le modèle seul dans RViz, sans Gazebo : `ros2 launch two_wheeled_robot guide_intelligent_rviz.launch.py gui:=true`.

## Points à valider
- Projet de départ : Gazebo Classic (`gazebo_ros`), non compatible directement avec Gazebo Sim moderne sur ROS Lyrical. Exécuter dans un environnement Humble + Gazebo Classic qui dispose des plugins gazebo_ros.
- Mesures issues de la CAO : entraxe des roues = 0,545 m ; diamètre du maillage des roues ≈ 0,20 m. La collision est simplifiée pour la stabilité.
- Convention SolidWorks : `right_wheel_joint` a une coordonnée y positive et `left_wheel_joint` y négative. Le plugin les associe donc respectivement aux côtés gauche et droit du repère ROS. Vérifier marche avant, rotation, odométrie.
- Les modèles restent orientés comme dans les fichiers SolidWorks ; confirmer leur pose et l'alignement physique avec le sol.
- Le LiDAR et la caméra sont simulés. Calibration et champs de vision ne sont pas des données constructeur validées.
- Les scripts Nav2, docking et cartes d'origine sont conservés, mais leur compatibilité avec les nouveaux repères, paramètres cinématiques et dimensions n'est pas encore vérifiée ; la navigation/docking autonome n'est pas validée par cette livraison.
- Si un modèle de collision simplifié ou un axe d'articulation interfère avec le sol, ajuster le URDF selon les résultats Gazebo.
