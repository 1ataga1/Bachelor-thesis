#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <thread>

class DualRobotPickAndPlaceNode : public rclcpp::Node
{
public:
  DualRobotPickAndPlaceNode(const rclcpp::NodeOptions& options)
  : rclcpp::Node("dual_robot_pick_and_place_node", options)
  {
    RCLCPP_INFO(get_logger(), "Nodo dual robot istanziato, inizializzo la scena.");
    
    timer_ = this->create_wall_timer(std::chrono::seconds(5), [this]() {
      try {
        setupMoveGroups();
        cleanupScene(); // Pulizia iniziale
        setupPlanningScene();
        
        timer_->cancel();
        this->executeDualRobotPickAndPlace();
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Errore durante l'inizializzazione: %s", e.what());
      }
    });
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  
  // Robot 1
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> robot1_arm_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> robot1_gripper_group_;
  
  // Robot 2
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> robot2_arm_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> robot2_gripper_group_;
  
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;
  
  // Costanti Robot 1
  const std::string ROBOT1_ARM_GROUP = "robot1_arm";
  const std::string ROBOT1_GRIPPER_GROUP = "robot1_gripper";
  const std::string ROBOT1_GRIPPER_FRAME = "robot1_gripper_robotiq_85_base_link";
  
  // Costanti Robot 2
  const std::string ROBOT2_ARM_GROUP = "robot2_arm";
  const std::string ROBOT2_GRIPPER_GROUP = "robot2_gripper";
  const std::string ROBOT2_GRIPPER_FRAME = "robot2_gripper_robotiq_85_base_link";
  
  const std::string OBJECT_ID = "target_object";


  void setupMoveGroups()
  {
    try {
      // Inizializzazione Robot 1
      robot1_arm_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), ROBOT1_ARM_GROUP);
      robot1_gripper_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), ROBOT1_GRIPPER_GROUP);
      
      // Inizializzazione Robot 2
      robot2_arm_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), ROBOT2_ARM_GROUP);
      robot2_gripper_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), ROBOT2_GRIPPER_GROUP);
      
      planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();
      
      // Configurazione Robot 1
      setupRobotParameters(robot1_arm_group_, robot1_gripper_group_, "Robot1");
      
      // Configurazione Robot 2
      setupRobotParameters(robot2_arm_group_, robot2_gripper_group_, "Robot2");
      
      RCLCPP_INFO(get_logger(), "MoveGroups per entrambi i robot inizializzati correttamente.");
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Errore nell'inizializzazione dei MoveGroups: %s", e.what());
      throw;
    }
  }

  void setupRobotParameters(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_group,
                           std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_group,
                           const std::string& robot_name)
  {
    // Parametri più conservativi per evitare auto-collisioni
    arm_group->setPlanningTime(20.0);
    arm_group->setNumPlanningAttempts(15);
    arm_group->setMaxVelocityScalingFactor(0.2);  // Più lento
    arm_group->setMaxAccelerationScalingFactor(0.2);  // Più lento
    arm_group->setGoalPositionTolerance(0.005);  // Più preciso
    arm_group->setGoalOrientationTolerance(0.05);  // Più preciso
    
    // Abilita il replan automatico
    arm_group->allowReplanning(true);
    arm_group->setReplanAttempts(5);
    
    gripper_group->setPlanningTime(10.0);
    gripper_group->setNumPlanningAttempts(5);
    
    RCLCPP_INFO(get_logger(), "%s parametri configurati", robot_name.c_str());
    RCLCPP_INFO_STREAM(get_logger(), robot_name << " Planning frame: " << arm_group->getPlanningFrame());
    RCLCPP_INFO_STREAM(get_logger(), robot_name << " End effector link: " << arm_group->getEndEffectorLink());
  }

  // Nuova funzione per pulire completamente la scena
  void cleanupScene()
  {
    RCLCPP_INFO(get_logger(), "Pulizia completa della scena...");
    
    try {
      // Rimuovi tutti gli oggetti attached
      auto attached_objects_map = planning_scene_interface_->getAttachedObjects();
      for (const auto& obj_pair : attached_objects_map) {
        moveit_msgs::msg::AttachedCollisionObject detach_obj;
        detach_obj.object.id = obj_pair.first;  // La chiave è l'ID dell'oggetto
        detach_obj.object.operation = detach_obj.object.REMOVE;
        planning_scene_interface_->applyAttachedCollisionObject(detach_obj);
        RCLCPP_INFO_STREAM(get_logger(), "Rimosso oggetto attached: " << obj_pair.first);
      }
      
      // Rimuovi tutti gli oggetti dalla scena
      std::vector<std::string> object_ids = planning_scene_interface_->getKnownObjectNames();
      if (!object_ids.empty()) {
        RCLCPP_INFO_STREAM(get_logger(), "Rimuovendo " << object_ids.size() << " oggetti dalla scena");
        planning_scene_interface_->removeCollisionObjects(object_ids);
      }
      
      std::this_thread::sleep_for(std::chrono::seconds(1));
      RCLCPP_INFO(get_logger(), "Scena pulita completamente");
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Errore nella pulizia della scena: " << e.what());
    }
  }

  void setupPlanningScene()
  {
    try {
      RCLCPP_INFO(get_logger(), "Setup della scena di pianificazione...");
      
      // Scena semplice senza tavolo per evitare collisioni
      RCLCPP_INFO(get_logger(), "Setup della scena completato (senza tavolo)");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Errore nel setup della planning scene: %s", e.what());
      throw;
    }
  }

  bool moveToNamedTarget(const std::string& target_name, 
                        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> group,
                        const std::string& description = "")
  {
    RCLCPP_INFO_STREAM(get_logger(), "Movimento verso: " << 
                      (description.empty() ? target_name : description));
    
    // Verifica che il target esista
    std::vector<std::string> named_targets = group->getNamedTargets();
    if (std::find(named_targets.begin(), named_targets.end(), target_name) == named_targets.end()) {
      RCLCPP_ERROR_STREAM(get_logger(), "Target named '" << target_name << "' non trovato!");
      return false;
    }
    
    group->setNamedTarget(target_name);
    
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    
    if (success) {
      auto result = group->execute(plan);
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO_STREAM(get_logger(), "Completato: " << 
                          (description.empty() ? target_name : description));
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Pausa per stabilizzazione
        return true;
      } else {
        RCLCPP_ERROR_STREAM(get_logger(), "Esecuzione fallita per: " << 
                           (description.empty() ? target_name : description));
        return false;
      }
    } else {
      RCLCPP_ERROR_STREAM(get_logger(), "Pianificazione fallita per: " << 
                         (description.empty() ? target_name : description));
      return false;
    }
  }

  void removeObjectFromScene()
  {
    RCLCPP_INFO(get_logger(), "Rimuovendo oggetto dalla scena...");
    
    try {
      std::vector<std::string> object_ids = {OBJECT_ID};
      planning_scene_interface_->removeCollisionObjects(object_ids);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // Tempo maggiore
      
      RCLCPP_INFO(get_logger(), "Oggetto rimosso dalla scena");
    } catch (const std::exception& e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Errore nella rimozione dell'oggetto: " << e.what());
    }
  }

  void addObjectToScene(double x, double y, double z = 0.1)
  {
    RCLCPP_INFO(get_logger(), "Aggiungendo oggetto alla scena...");
    
    try {
      // Prima rimuovi l'oggetto se esiste già
      removeObjectFromScene();
      
      moveit_msgs::msg::CollisionObject object;
      object.id = OBJECT_ID;
      object.header.frame_id = "world";  // Usa frame world per entrambi i robot
      object.header.stamp = this->now();
      object.operation = object.ADD;

      shape_msgs::msg::SolidPrimitive primitive;
      primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
      primitive.dimensions = {0.08, 0.015};  // height, radius - oggetto più piccolo
      object.primitives.push_back(primitive);

      geometry_msgs::msg::Pose pose;
      pose.position.x = x;
      pose.position.y = y;
      pose.position.z = z;
      pose.orientation.w = 1.0;
      object.primitive_poses.push_back(pose);

      planning_scene_interface_->applyCollisionObject(object);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      
      RCLCPP_INFO(get_logger(), "Oggetto aggiunto alla scena in posizione (%.2f, %.2f, %.2f)", x, y, z);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Errore nell'aggiunta dell'oggetto: " << e.what());
    }
  }

  void attachObject(const std::string& gripper_frame, const std::string& robot_name)
  {
    RCLCPP_INFO_STREAM(get_logger(), "Attaccando oggetto al gripper di " << robot_name << "...");
    
    try {
      moveit_msgs::msg::AttachedCollisionObject attached_object;
      attached_object.link_name = gripper_frame;
      attached_object.object.id = OBJECT_ID;
      attached_object.object.operation = attached_object.object.ADD;
      
      // Specifica i link del gripper che possono toccare l'oggetto
      std::string robot_prefix = (robot_name == "Robot1") ? "robot1_" : "robot2_";
      attached_object.touch_links = {
        gripper_frame,
        robot_prefix + "gripper_robotiq_85_left_finger_tip_link",
        robot_prefix + "gripper_robotiq_85_right_finger_tip_link",
        robot_prefix + "gripper_robotiq_85_left_finger_link",
        robot_prefix + "gripper_robotiq_85_right_finger_link"
      };
      
      planning_scene_interface_->applyAttachedCollisionObject(attached_object);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      
      RCLCPP_INFO_STREAM(get_logger(), "Oggetto attaccato al gripper di " << robot_name);
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Errore nell'attaccare l'oggetto a " << robot_name << ": " << e.what());
    }
  }

  void detachObject(const std::string& gripper_frame, const std::string& robot_name)
  {
    RCLCPP_INFO_STREAM(get_logger(), "Staccando oggetto dal gripper di " << robot_name << "...");
    
    try {
      moveit_msgs::msg::AttachedCollisionObject attached_object;
      attached_object.link_name = gripper_frame;
      attached_object.object.id = OBJECT_ID;
      attached_object.object.operation = attached_object.object.REMOVE;
      
      planning_scene_interface_->applyAttachedCollisionObject(attached_object);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      
      RCLCPP_INFO_STREAM(get_logger(), "Oggetto staccato dal gripper di " << robot_name);
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Errore nel staccare l'oggetto da " << robot_name << ": " << e.what());
    }
  }

  void executeDualRobotPickAndPlace()
  {
    try {
      RCLCPP_INFO(get_logger(), "=== INIZIANDO SEQUENZA DUAL ROBOT PICK AND PLACE SEQUENZIALE ===");
      
      // 1. Pulizia iniziale completa
      //cleanupScene();
      
      // 2. Entrambi i robot vanno alla posizione home (inizializzazione)
      RCLCPP_INFO(get_logger(), "--- FASE 1: POSIZIONI INIZIALI ---");
      if (!moveToNamedTarget("robot1_home", robot1_arm_group_, "Robot1 movimento alla posizione home")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento a home per Robot1");
        return;
      }
      
      if (!moveToNamedTarget("robot2_home", robot2_arm_group_, "Robot2 movimento alla posizione home")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento a home per Robot2");
        return;
      }
      
      // 3. Aprire entrambi i gripper
      if (!moveToNamedTarget("robot1_open", robot1_gripper_group_, "Robot1 apertura gripper")) {
        RCLCPP_ERROR(get_logger(), "Fallito nell'aprire il gripper per Robot1");
        return;
      }
      
      if (!moveToNamedTarget("robot2_open", robot2_gripper_group_, "Robot2 apertura gripper")) {
        RCLCPP_ERROR(get_logger(), "Fallito nell'aprire il gripper per Robot2");
        return;
      }
      
      // =============================================
      // FASE ROBOT 1: CICLO COMPLETO PICK AND PLACE
      // =============================================
      RCLCPP_INFO(get_logger(), "--- FASE 2: ROBOT1 CICLO COMPLETO ---");

      // Aggiungi l'oggetto nella posizione di pick del Robot1
      addObjectToScene(0.5, -0.25, 0.05);  // Posizione iniziale per robot1_pick_pose

      // Robot1 va alla posizione di pick
      if (!moveToNamedTarget("robot1_pre_pick", robot1_arm_group_, "Robot1 movimento alla posizione di pre-pick")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento alla posizione di pick per Robot1");
        return;
      }
      
      // Robot1 va alla posizione di pick
      if (!moveToNamedTarget("robot1_pick_pose", robot1_arm_group_, "Robot1 movimento alla posizione di pick")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento alla posizione di pick per Robot1");
        return;
      }
      
      // Robot1 chiude il gripper per afferrare
      if (!moveToNamedTarget("robot1_close", robot1_gripper_group_, "Robot1 chiusura gripper per afferrare")) {
        RCLCPP_WARN(get_logger(), "Problema nel chiudere il gripper di Robot1, continuo comunque");
      }
      
      // Attacca l'oggetto al gripper di Robot1
      attachObject(ROBOT1_GRIPPER_FRAME, "Robot1");
      removeObjectFromScene();
      RCLCPP_INFO(get_logger(), "Robot1 ha afferrato l'oggetto!");
      
      // Robot1 va alla posizione di place
      if (!moveToNamedTarget("robot1_place_pose", robot1_arm_group_, "Robot1 movimento alla posizione di place")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento alla posizione di place per Robot1");
        return;
      }
      
      // Robot1 rilascia l'oggetto
      if (!moveToNamedTarget("robot1_open", robot1_gripper_group_, "Robot1 apertura gripper per rilascio")) {
        RCLCPP_WARN(get_logger(), "Problema nell'aprire il gripper di Robot1, continuo comunque");
      }
      
      // Stacca l'oggetto da Robot1 e lo riposiziona nella scena
      detachObject(ROBOT1_GRIPPER_FRAME, "Robot1");
      addObjectToScene(0.3, -0.5, 0.05);
      RCLCPP_INFO(get_logger(), "Robot1 ha rilasciato l'oggetto!");

      // *** MOVIMENTO SICURO: Robot2 va anche lui alla posizione safe prima di home ***
      if (!moveToNamedTarget("robot1_post_place", robot1_arm_group_, "Robot1 movimento alla posizione safe intermedia")) {
        RCLCPP_WARN(get_logger(), "Fallito movimento a posizione safe per Robot1, provo direttamente home");
      }
      
      // Robot1 torna alla posizione home
      if (!moveToNamedTarget("robot1_home", robot1_arm_group_, "Robot1 ritorno alla posizione home")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel ritorno a home per Robot1");
        return;
      }
      
      RCLCPP_INFO(get_logger(), "*** ROBOT1 HA COMPLETATO IL SUO CICLO! ***");
      std::this_thread::sleep_for(std::chrono::seconds(1)); // Pausa tra i robot
      
      // =============================================
      // FASE ROBOT 2: CICLO COMPLETO PICK AND PLACE
      // =============================================
      RCLCPP_INFO(get_logger(), "--- FASE 3: ROBOT2 CICLO COMPLETO ---");

      
      // Robot2 va alla posizione di pick (dove Robot1 ha lasciato l'oggetto)
      if (!moveToNamedTarget("robot2_pick_pose", robot2_arm_group_, "Robot2 movimento alla posizione di pick")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento alla posizione di pick per Robot2");
        return;
      }
      
      // Robot2 chiude il gripper per afferrare l'oggetto
      if (!moveToNamedTarget("robot2_close", robot2_gripper_group_, "Robot2 chiusura gripper per afferrare")) {
        RCLCPP_WARN(get_logger(), "Problema nel chiudere il gripper di Robot2, continuo comunque");
      }
      
      // Attacca l'oggetto al gripper di Robot2
      attachObject(ROBOT2_GRIPPER_FRAME, "Robot2");
      removeObjectFromScene();
      RCLCPP_INFO(get_logger(), "Robot2 ha afferrato l'oggetto!");
      
      // Robot2 va alla posizione finale di place
      if (!moveToNamedTarget("robot2_place_pose", robot2_arm_group_, "Robot2 movimento alla posizione finale di place")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel movimento alla posizione finale di place per Robot2");
        return;
      }
      
      // Robot2 rilascia l'oggetto nella posizione finale
      if (!moveToNamedTarget("robot2_open", robot2_gripper_group_, "Robot2 apertura gripper per rilascio finale")) {
        RCLCPP_WARN(get_logger(), "Problema nell'aprire il gripper di Robot2, continuo comunque");
      }
      
      // Stacca l'oggetto da Robot2
      detachObject(ROBOT2_GRIPPER_FRAME, "Robot2");
      //qua deve spownare l'oggetto nella posizione finale che però ad ora non ho
      addObjectToScene(0.46, -1.28, 0.05);

      RCLCPP_INFO(get_logger(), "Robot2 ha rilasciato l'oggetto nella posizione finale!");

      // *** MOVIMENTO SICURO: Robot2 va anche lui alla posizione safe prima di home ***
      if (!moveToNamedTarget("robot2_post_place", robot2_arm_group_, "Robot2 movimento alla posizione safe intermedia")) {
        RCLCPP_WARN(get_logger(), "Fallito movimento a posizione safe per Robot2, provo direttamente home");
      }
      
      // Robot2 torna alla posizione home
      if (!moveToNamedTarget("robot2_home", robot2_arm_group_, "Robot2 ritorno alla posizione home")) {
        RCLCPP_ERROR(get_logger(), "Fallito nel ritorno a home per Robot2");
        return;
      }

      RCLCPP_INFO(get_logger(), "*** ROBOT2 HA COMPLETATO IL SUO CICLO! ***");

      addObjectToScene(0.3, -0.5, 0.05);
      
      RCLCPP_INFO(get_logger(), "=== SEQUENZA DUAL ROBOT PICK AND PLACE SEQUENZIALE COMPLETATA CON SUCCESSO! ===");
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Errore durante l'esecuzione del Dual Robot Pick and Place: %s", e.what());
    }
    return;
  }
};

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(DualRobotPickAndPlaceNode)
