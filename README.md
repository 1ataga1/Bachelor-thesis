# IMPLEMENTAZIONE DI UN‘APPLICAZIONE DI PICK AND PLACE CON DUE MANIPOLATORI ROBOTICI IN AMBIENTE ROS 2 - MOVEIT 2

Pacchetto ROS 2 + MoveIt 2 per la pianificazione e l'esecuzione di una sequenza **pick-and-place dual robot** con due manipolatori UR e gripper Robotiq. Il progetto è nato per la scrittura della tesi di laurea triennale in Ingegneria INformatica presso l'università di Bologna. 

## Contenuto del repository

Questo pacchetto contiene:

- configurazioni MoveIt (`config/`)
- launch file (`launch/`)
- sorgente C++ del nodo principale (`src/pick_and_place.cpp`)
- descrizioni robot (`urdf/`)
- mesh (`meshes/`)

---

## Requisiti

- Linux (consigliato Ubuntu 22.04)
- ROS 2 (consigliato Humble)
- MoveIt 2
- `colcon`
- `rosdep`

> Nota: le dipendenze ROS/MoveIt sono esterne alla repo e devono essere installate nel sistema.

---

## Esecuzione

Avvio demo completa (MoveIt + RViz + nodo pick-and-place):

```bash
ros2 launch tesi_fin demo.launch.py
```

Il nodo principale è registrato come componente `rclcpp_components`:

- plugin: `DualRobotPickAndPlaceNode`
- eseguibile componente: `dual_robot_pick_and_place_node`

---

## Sequenza implementata

La logica principale esegue una sequenza **sequential dual-robot**:

1. inizializzazione scena e MoveGroup
2. entrambi i robot in home + apertura gripper
3. Robot 1: pick -> trasporto -> place
4. Robot 2: pick dall'area intermedia -> place finale
5. ritorno in pose di sicurezza/home

Sono usate pose nominate definite in SRDF/MoveIt config.

---

## Autore

Agata Mazzani
