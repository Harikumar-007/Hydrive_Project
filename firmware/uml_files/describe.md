# 🚦 System State Flow Documentation

## 📋 Overview

This document explains the high-level flow of the embedded system and its state-based transitions.

At startup, the system enters an initialization phase (`INIT`). Then it transitions through several states based on incoming events like MQTT commands, power loss, or user actions.

---

## 🔄 State Transition Flow (Mermaid Diagram)

> ✅ You can view this diagram using a Mermaid-enabled Markdown renderer like **VS Code**, **Typora**, or **Obsidian**.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> IDLE : Init Complete
    IDLE --> LEARNING : MQTT Start Command
    LEARNING --> RUN : Learning Complete
    RUN --> STOPPED : MQTT Stop Command
    STOPPED --> IDLE : Reset Done
    RUN --> POWER_FAIL : Power Cut
    POWER_FAIL --> SHUTDOWN : > 1 min timeout
    POWER_FAIL --> LOCK : Power Restored < 1 min
    LOCK --> IDLE : User Power On
    EMR --> LOCK : EMR Triggered

    state RUN {
        PLANT_MODE --> SHOW_MODE : User Select
        SHOW_MODE --> PLANT_MODE : User Select
    }

    LEARNING --> RUN : Data Sync
    RUN --> LEARNING : Data Feedback
   ```

----------

## 🔁 System Flow Description

### 🔹 INIT → IDLE

-   The system starts in the `INIT` state.
    
-   Performs all hardware/software initialization.
    
-   Transitions to `IDLE` when setup is complete.
    

----------

### 🔹 IDLE → LEARNING → RUN

-   Triggered by an MQTT `Start` command.
    
-   System enters a **LEARNING** state to calibrate and collect data.
    
-   Once learning completes, it transitions to the `RUN` state.
    

----------

### 🔹 LEARNING <--> RUN

-   While the system is in `RUN`, the `LEARNING` module continues in parallel.
    
-   Learning state dynamically refines system parameters during operation.
    
-   Bidirectional communication between learning and runtime control.
    

----------

### 🔹 RUN State

In the `RUN` state, the system actively controls the machine using a **Cascaded Control System**.

**Modes:**

-   **Plant Mode**:
    
    -   Implements transfer function with **PID control** to minimize error.
        
    -   Used for real-time plant-level operations.
        
-   **Show Mode**:
    
    -   Demonstrates actuator and transducer integration.
        
    -   Visual/test mode without affecting plant control.
        

----------

### 🔹 RUN → STOPPED → IDLE

-   A `Stop` command via MQTT moves the system to `STOPPED`.
    
-   After reset, it transitions back to `IDLE`.
    

----------

### 🔹 RUN → POWER_FAIL → LOCK or SHUTDOWN

-   If power is cut:
    
    -   Data is stored automatically.
        
    -   Waits for **1 minute**.
        
        -   If power resumes → enters `LOCK` state (awaits manual restart).
            
        -   If timeout occurs → enters `SHUTDOWN`.
            

----------

### 🔹 LOCK → IDLE

-   `LOCK` state protects the system post-EMR or power loss.
    
-   Manual user input is required to resume.
    

----------

## 📊 State & Event Transition Table
| Current State | Event                 | Next State  | Action                                |
| ------------- | --------------------- | ----------- | ------------------------------------- |
| INIT          | Init Complete         | IDLE        | Initialization complete               |
| IDLE          | MQTT Start Command    | LEARNING    | Begin learning/calibration            |
| LEARNING      | Learning Complete     | RUN         | Enter control mode                    |
| RUN           | MQTT Stop Command     | STOPPED     | Stop all operations                   |
| STOPPED       | Reset Complete        | IDLE        | Reset system state                    |
| RUN           | Power Cut             | POWER_FAIL  | Save data, wait for power             |
| POWER_FAIL    | Power Resumed < 1 min | LOCK        | Await user power-on                   |
| POWER_FAIL    | Timeout > 1 min       | SHUTDOWN    | System shutdown                       |
| LOCK          | User Power On         | IDLE        | Resume normal operation               |
| RUN           | EMR Triggered         | LOCK        | Emergency triggered, enter safe state |

----------



