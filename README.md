# System Architecture Diagrams
**CARLA-based Autonomous Lane Keeping System with MPC Control**

IEEE-style technical diagrams for research documentation.

---

## 1️⃣ System Architecture Diagram (Block Diagram)

**Purpose:** High-level overview of the complete perception-planning-control stack

```mermaid
graph TD
    subgraph PERCEPTION["PERCEPTION LAYER"]
        CAM[RGB Camera<br/>320x240]
        UNET[UNet Segmentation<br/>GPU/CUDA]
        BEV[BEV Transform<br/>Inverse Perspective]
        POLY[Polynomial Fitting<br/>Sliding Window]
        MORPH[Morphological Ops<br/>Dilate + Close]
        
        CAM -->|RGB Frame| UNET
        UNET -->|Lane Mask<br/>Probability| MORPH
        MORPH -->|Binary Mask| BEV
        BEV -->|Warped BEV| POLY
        POLY -->|Lane Coeffs<br/>a2x2 + a1x + a0| CTE_COMP
    end
    
    subgraph PLANNING["PLANNING LAYER"]
        WP[CARLA Waypoints<br/>Global Planner]
        FUSION[Lane-Waypoint Fusion<br/>Adaptive Weight]
        CTE_COMP[CTE & Heading<br/>Computation]
        KALMAN[Kalman Tracker<br/>Temporal Smoothing]
        
        WP -->|WP State<br/>cte psi kappa| FUSION
        CTE_COMP -->|Lane State<br/>cte psi kappa| FUSION
        FUSION -->|Fused State<br/>a*WP + b*Lane| KALMAN
        KALMAN -->|Smoothed<br/>Trajectory| REF
    end
    
    subgraph CONTROL["CONTROL LAYER"]
        REF[Reference Path<br/>30m Lookahead]
        MPC[Nonlinear MPC<br/>CasADi + IPOPT]
        SAFETY[Safety Override<br/>Constraints]
        
        REF -->|x_ref y_ref<br/>v_ref| MPC
        MPC -->|delta a<br/>N=15 steps| SAFETY
        SAFETY -->|Safe Control| VEHICLE
    end
    
    subgraph SIMULATION["SIMULATION LAYER"]
        VEHICLE[CARLA Vehicle<br/>Bicycle Model]
        PHYSICS[UE4 Physics<br/>Engine]
        
        VEHICLE -->|Apply Control| PHYSICS
        PHYSICS -->|State Update| VEHICLE
        VEHICLE -.->|Sensor Data| CAM
        VEHICLE -.->|Odometry| MPC
    end
    
    style PERCEPTION fill:#e3f2fd
    style PLANNING fill:#fff3e0
    style CONTROL fill:#f3e5f5
    style SIMULATION fill:#e8f5e9
```

---

## 2️⃣ Lane Detection Workflow (Processing Pipeline)

**Purpose:** Detailed algorithm flow from raw image to lane geometry

```mermaid
graph TD
    START([Camera Frame<br/>320x240 RGB]) --> RESIZE[Resize & Normalize<br/>mu=0.5 sigma=0.5]
    
    RESIZE --> INFERENCE[UNet Inference<br/>CUDA Backend]
    INFERENCE -->|Probability Map| THRESH[Thresholding<br/>p greater than 0.5]
    
    THRESH --> DILATE1[Morphological Dilate<br/>Kernel 3x3]
    DILATE1 --> CLOSE[Morphological Close<br/>Kernel 15x8]
    CLOSE --> DILATE2[Vertical Dilate<br/>Kernel 3x14]
    
    DILATE2 --> BEV_WARP[BEV Transformation<br/>IPM Warp Matrix]
    BEV_WARP --> QUALITY{Mask Quality<br/>Check}
    
    QUALITY -->|Valid| HISTOGRAM[Histogram Peak<br/>Detection]
    QUALITY -->|Invalid| FALLBACK[Fallback to<br/>Waypoints Only]
    
    HISTOGRAM --> WINDOW[Sliding Window<br/>N=12 windows]
    WINDOW --> CLUSTER[Lane Clustering<br/>Left Right Center]
    
    CLUSTER --> POLYFIT[Polynomial Regression<br/>2nd Order]
    POLYFIT --> VALIDATE{Geometry<br/>Validation}
    
    VALIDATE -->|Valid| CTE_CALC[Compute CTE and psi<br/>at vehicle origin]
    VALIDATE -->|Invalid| FALLBACK
    
    CTE_CALC --> CURV[Compute Curvature<br/>kappa = 2*a2]
    CURV --> OUTPUT([TrajectoryOutput<br/>cte psi kappa conf])
    
    FALLBACK --> OUTPUT
    
    style START fill:#4caf50
    style OUTPUT fill:#2196f3
    style INFERENCE fill:#ff9800
    style QUALITY fill:#f44336
    style VALIDATE fill:#f44336
```

---

## 3️⃣ Control Logic Flowchart (Decision Logic)

**Purpose:** Decision tree for fusion strategy and control mode selection

```mermaid
flowchart LR
    START([New Frame<br/>t = k]) --> CHECK_WP{Waypoints<br/>Available?}
    
    CHECK_WP -->|Yes| CHECK_LANE{Lane Detection<br/>Valid?}
    CHECK_WP -->|No| LANE_ONLY[Mode: LANE+MPC<br/>Use Lane Only]
    
    CHECK_LANE -->|Yes| CHECK_CONF{Lane Confidence<br/>conf > theta_low?}
    CHECK_LANE -->|No| WP_ONLY[Mode: WP_PRIMARY<br/>Use WP Only]
    
    CHECK_CONF -->|Yes| CHECK_GEOM{Geometry<br/>Valid?}
    CHECK_CONF -->|No| WP_ONLY
    
    CHECK_GEOM -->|Yes| COMPUTE_WEIGHT[Compute Fusion Weight<br/>w = f conf kappa]
    CHECK_GEOM -->|No High kappa| WP_ONLY
    CHECK_GEOM -->|No Low kappa| COMPUTE_WEIGHT
    
    COMPUTE_WEIGHT --> FUSION_NODE[Adaptive Fusion<br/>cte = 1-w*WP + w*Lane]
    
    FUSION_NODE --> KALMAN[Kalman Smoothing<br/>Q=0.08 R=0.005]
    LANE_ONLY --> KALMAN
    WP_ONLY --> KALMAN
    
    KALMAN --> BUILD_REF[Build Reference Path<br/>Lookahead 30m]
    BUILD_REF --> MPC_SOLVE[Solve MPC<br/>IPOPT Optimizer]
    
    MPC_SOLVE --> CHECK_SOL{Solution<br/>Converged?}
    
    CHECK_SOL -->|Yes| SAFETY{Safety<br/>Check}
    CHECK_SOL -->|No| REDUCE[Reduce Horizon<br/>N: 15 to 8]
    
    REDUCE --> RETRY{Retry Count<br/>less than 3?}
    RETRY -->|Yes| MPC_SOLVE
    RETRY -->|No| EMERGENCY[Emergency<br/>Reduce Speed]
    
    SAFETY -->|Pass| SAFE[Steering Rate Limit<br/>max delta per dt]
    SAFETY -->|Fail| OVERRIDE[Safety Override<br/>Brake]
    
    SAFE --> APPLY[Apply Control<br/>delta throttle brake]
    OVERRIDE --> APPLY
    EMERGENCY --> APPLY
    
    APPLY --> ENDNODE([Control Output<br/>to CARLA])
    
    style START fill:#4caf50
    style ENDNODE fill:#2196f3
    style CHECK_WP fill:#FFC107,color:#000
    style CHECK_LANE fill:#FFC107,color:#000
    style CHECK_CONF fill:#FFC107,color:#000
    style CHECK_GEOM fill:#FFC107,color:#000
    style CHECK_SOL fill:#FFC107,color:#000
    style SAFETY fill:#FFC107,color:#000
    style RETRY fill:#FFC107,color:#000
```

---

## 4️⃣ CARLA Client-Server Architecture

**Purpose:** Communication protocol between simulation server and autonomous agent

```mermaid
graph LR
    subgraph SERVER["CARLA SERVER UE4"]
        UE4[Unreal Engine 4<br/>Rendering]
        PHYS[Physics Engine<br/>Vehicle Dynamics]
        SENS[Sensor Rendering<br/>RGB Depth Semantic]
        TRAFFIC[Traffic Manager<br/>NPCs]
    end
    
    subgraph CLIENT["CLIENT Python"]
        CONN[TCP Connection<br/>Port 2000]
        PERCEPTION[Perception Module<br/>UNet BEV]
        FUSION_MOD[Fusion Module<br/>WP Lane]
        MPC_MOD[MPC Controller<br/>CasADi]
        CONTROL_OUT[Control Output<br/>VehicleControl]
    end
    
    UE4 --> PHYS
    PHYS --> SENS
    TRAFFIC --> PHYS
    
    CONN --> PERCEPTION
    PERCEPTION --> FUSION_MOD
    FUSION_MOD --> MPC_MOD
    MPC_MOD --> CONTROL_OUT
    
    SENS -->|Sensor Data<br/>RGB Odometry| CONN
    CONTROL_OUT -->|Vehicle Control<br/>Steer Throttle Brake| UE4
    
    style SERVER fill:#ffcdd2
    style CLIENT fill:#c5e1a5
```

---

## 5️⃣ GPU Acceleration Layer Diagram

**Purpose:** Hardware-software stack for real-time deep learning inference

```mermaid
graph TB
    subgraph APP["APPLICATION LAYER"]
        PIPELINE[LaneTrajectoryPipeline<br/>Python]
        DETECTOR[UNet Detector<br/>nn.Module]
    end
    
    subgraph FRAMEWORK["DEEP LEARNING FRAMEWORK"]
        TORCH[PyTorch 2.x<br/>Autograd Engine]
        CUDNN[cuDNN Library<br/>Optimized Kernels]
    end
    
    subgraph BACKEND["COMPUTE BACKEND"]
        CUDA[CUDA Runtime<br/>11.8 / 12.x]
        ROCM[ROCm<br/>AMD Alternative]
        CPU_FALLBACK[CPU Fallback<br/>NumPy OpenCV]
    end
    
    subgraph HARDWARE["HARDWARE LAYER"]
        NVIDIA[NVIDIA GPU<br/>RTX 3080 Ti]
        AMD[AMD GPU<br/>RX 6000 7000]
        CPU_HW[CPU<br/>x86-64]
    end
    
    PIPELINE --> DETECTOR
    DETECTOR --> TORCH
    TORCH --> CUDNN
    CUDNN --> CUDA
    CUDA --> NVIDIA
    
    TORCH -.->|Fallback Path| CPU_FALLBACK
    CPU_FALLBACK -.-> CPU_HW
    
    TORCH -.->|Alternative| ROCM
    ROCM -.-> AMD
    
    style APP fill:#e1f5fe
    style FRAMEWORK fill:#fff9c4
    style BACKEND fill:#f3e5f5
    style HARDWARE fill:#ffebee
    style CPU_FALLBACK stroke-dasharray: 5 5
    style ROCM stroke-dasharray: 5 5
```

---

## 6️⃣ UNet Training Pipeline

**Purpose:** End-to-end deep learning training workflow for lane segmentation model

```mermaid
graph TD
    subgraph DATA["DATA PREPARATION"]
        CARLA_DS[CARLA Dataset<br/>images + masks]
        SPLIT[Train Val Test Split<br/>70 15 15 percent]
        LOADER[DataLoader<br/>Batch Size=8]
        
        CARLA_DS --> SPLIT
        SPLIT --> LOADER
    end
    
    subgraph AUGMENT["DATA AUGMENTATION Train Only"]
        RESIZE[Resize<br/>480x640]
        HFLIP[Horizontal Flip<br/>p=0.5]
        BRIGHT[Brightness Contrast<br/>p=0.3]
        NOISE[Gaussian Noise<br/>p=0.2]
        BLUR[Blur<br/>p=0.2]
        NORM[Normalize<br/>mu=0.485 0.456 0.406<br/>sigma=0.229 0.224 0.225]
        
        LOADER --> RESIZE
        RESIZE --> HFLIP
        HFLIP --> BRIGHT
        BRIGHT --> NOISE
        NOISE --> BLUR
        BLUR --> NORM
    end
    
    subgraph MODEL["DSUNet ARCHITECTURE"]
        INPUT[Input<br/>3x480x640]
        
        ENC1[Encoder Block 1<br/>64 channels]
        POOL1[MaxPool 2x2]
        ENC2[Encoder Block 2<br/>128 channels]
        POOL2[MaxPool 2x2]
        ENC3[Encoder Block 3<br/>256 channels]
        POOL3[MaxPool 2x2]
        ENC4[Encoder Block 4<br/>512 channels]
        POOL4[MaxPool 2x2]
        
        BOTTLE[Bottleneck<br/>1024 channels]
        
        UP4[ConvTranspose2d<br/>upsample 2x]
        DEC4[Decoder Block 4<br/>512 channels]
        UP3[ConvTranspose2d<br/>upsample 2x]
        DEC3[Decoder Block 3<br/>256 channels]
        UP2[ConvTranspose2d<br/>upsample 2x]
        DEC2[Decoder Block 2<br/>128 channels]
        UP1[ConvTranspose2d<br/>upsample 2x]
        DEC1[Decoder Block 1<br/>64 channels]
        
        OUTPUT[Output Conv<br/>1x480x640]
        
        INPUT --> ENC1
        ENC1 --> POOL1 --> ENC2
        ENC2 --> POOL2 --> ENC3
        ENC3 --> POOL3 --> ENC4
        ENC4 --> POOL4 --> BOTTLE
        
        BOTTLE --> UP4
        UP4 --> DEC4
        ENC4 -.->|Skip Connection| DEC4
        DEC4 --> UP3
        UP3 --> DEC3
        ENC3 -.->|Skip Connection| DEC3
        DEC3 --> UP2
        UP2 --> DEC2
        ENC2 -.->|Skip Connection| DEC2
        DEC2 --> UP1
        UP1 --> DEC1
        ENC1 -.->|Skip Connection| DEC1
        DEC1 --> OUTPUT
    end
    
    subgraph TRAINING["TRAINING LOOP"]
        FORWARD[Forward Pass<br/>Logits Output]
        LOSS_COMP[Loss Computation]
        DICE[Dice Loss<br/>w=0.5]
        BCE[BCE Loss<br/>w=0.3]
        FOCAL[Focal Loss<br/>alpha=0.25 gamma=2.0<br/>w=0.2]
        COMBINED[Combined Loss<br/>L = 0.5*Dice + 0.3*BCE + 0.2*Focal]
        
        BACKWARD[Backward Pass<br/>Gradient Computation]
        OPTIMIZER[Adam Optimizer<br/>lr=1e-3<br/>weight_decay=1e-4]
        UPDATE[Parameter Update<br/>theta = theta - alpha*grad_L]
        
        NORM --> INPUT
        OUTPUT --> FORWARD
        FORWARD --> LOSS_COMP
        LOSS_COMP --> DICE
        LOSS_COMP --> BCE
        LOSS_COMP --> FOCAL
        DICE --> COMBINED
        BCE --> COMBINED
        FOCAL --> COMBINED
        COMBINED --> BACKWARD
        BACKWARD --> OPTIMIZER
        OPTIMIZER --> UPDATE
    end
    
    subgraph VALIDATION["VALIDATION AND MONITORING"]
        VAL_FORWARD[Validation Forward<br/>no_grad]
        SIGMOID[Sigmoid<br/>Threshold p>0.5]
        METRICS[Compute Metrics<br/>IoU Dice F1<br/>Precision Recall]
        TENSORBOARD[TensorBoard Logging<br/>Loss Metrics LR]
        
        UPDATE --> VAL_FORWARD
        VAL_FORWARD --> SIGMOID
        SIGMOID --> METRICS
        METRICS --> TENSORBOARD
    end
    
    subgraph SCHEDULE["LEARNING RATE SCHEDULING"]
        LR_SCHEDULE[ReduceLROnPlateau<br/>factor=0.5<br/>patience=5]
        CHECK_IMPROVE{Val Loss<br/>Improved?}
        
        TENSORBOARD --> LR_SCHEDULE
        LR_SCHEDULE --> CHECK_IMPROVE
        CHECK_IMPROVE -->|No for 5 epochs| REDUCE_LR[Reduce LR<br/>lr = lr x 0.5]
        CHECK_IMPROVE -->|Yes| KEEP_LR[Keep LR]
        REDUCE_LR --> OPTIMIZER
        KEEP_LR --> OPTIMIZER
    end
    
    subgraph CHECKPOINT["CHECKPOINT MANAGEMENT"]
        SAVE_BEST_LOSS{Best Val Loss?}
        SAVE_BEST_IOU{Best Val IoU?}
        SAVE_CKPT{Epoch % 10 == 0?}
        
        SAVE_LOSS[Save best_model_loss.pth]
        SAVE_IOU[Save best_model_iou.pth]
        SAVE_EPOCH[Save checkpoint_epoch_N.pth]
        
        METRICS --> SAVE_BEST_LOSS
        SAVE_BEST_LOSS -->|Yes| SAVE_LOSS
        METRICS --> SAVE_BEST_IOU
        SAVE_BEST_IOU -->|Yes| SAVE_IOU
        METRICS --> SAVE_CKPT
        SAVE_CKPT -->|Yes| SAVE_EPOCH
    end
    
    SAVE_EPOCH -.->|Next Epoch| LOADER
    
    style DATA fill:#e3f2fd
    style AUGMENT fill:#fff3e0
    style MODEL fill:#f3e5f5
    style TRAINING fill:#ffebee
    style VALIDATION fill:#e8f5e9
    style SCHEDULE fill:#fce4ec
    style CHECKPOINT fill:#f1f8e9
```

### DSUNet Architecture Details

**Depthwise Separable Convolution:**
```
DSConv(x) = Pointwise(Depthwise(x))
  - Depthwise: Conv2d(groups=C_in)
  - Pointwise: Conv2d(kernel=1x1)
  - Parameters: 5.16x lighter than standard Conv
```

**Encoder Block:**
```
DSConvBlock(x) = DSConv_2(DSConv_1(x))
  - 2x Depthwise Separable Convolutions
  - BatchNorm + ReLU activation
```

**Skip Connections:**
```
dec_i = Decoder(Concat[Upsample(enc_{i+1}), enc_i])
```

### Loss Function Formulation

**1. Dice Loss** (Overlap-based):
```
Dice = 1 - (2*|Y AND Y_hat| + epsilon) / (|Y| + |Y_hat| + epsilon)

where:
  Y = ground truth mask
  Y_hat = predicted mask (after sigmoid)
  epsilon = smoothing factor = 1.0
```

**2. Binary Cross-Entropy Loss**:
```
BCE = -1/N SUM_i [y_i * log(y_hat_i) + (1-y_i) * log(1-y_hat_i)]
```

**3. Focal Loss** (Class imbalance handling):
```
Focal = -alpha * (1-p_t)^gamma * log(p_t)

where:
  p_t = y_hat if y=1 else 1-y_hat
  alpha = 0.25  (balance factor)
  gamma = 2.0   (focusing parameter)
```

**Combined Loss:**
```
L_total = 0.5*L_dice + 0.3*L_bce + 0.2*L_focal
```

### Training Hyperparameters

| Parameter | Value | Description |
|-----------|-------|-------------|
| **Optimizer** | Adam | Adaptive moment estimation |
| **Learning Rate** | 1e-3 | Initial learning rate |
| **Weight Decay** | 1e-4 | L2 regularization |
| **LR Schedule** | ReduceLROnPlateau | factor=0.5, patience=5 |
| **Batch Size** | 8 | GPU memory constraint |
| **Epochs** | 100 | Full training cycles |
| **Image Size** | 480x640 | Resize from 320x240 |
| **Base Channels** | 64 | UNet channel multiplier |
| **Model Params** | ~6M | 5.16x lighter than standard UNet |

### Data Augmentation Strategy

**Training Augmentations:**
- **Geometric:** HorizontalFlip (p=0.5)
- **Photometric:** RandomBrightnessContrast (p=0.3)
- **Noise:** GaussianNoise (p=0.2), Blur (p=0.2)
- **Normalization:** ImageNet statistics

**Validation/Test:**
- Only Resize + Normalize (no augmentation)

### Evaluation Metrics

**Pixel-wise Metrics:**
```
IoU = TP / (TP + FP + FN)
Dice = 2*TP / (2*TP + FP + FN)
Precision = TP / (TP + FP)
Recall = TP / (TP + FN)
F1 = 2*Precision*Recall / (Precision + Recall)
```

**Performance Targets:**
- IoU > 0.85 (good lane detection)
- Dice > 0.90 (strong overlap)
- Inference < 20ms (real-time constraint)

---

## Mathematical Formulation

### Lane Detection (Phase P5)

**Cross-Track Error (CTE):**
```
cte = y_center(x=0) = c_0
```

**Heading Error:**
```
psi = arctan(dy/dx|_x=0) = arctan(c_1)
```

**Curvature:**
```
kappa = 2*c_2 / (1 + c_1^2)^(3/2) approx 2*c_2  (for small c_1)
```

### Fusion Strategy

**Adaptive Weight:**
```
w_unet = w_base * min(1, (conf - theta_low)/(theta_high - theta_low))

If |kappa| > kappa_threshold:
    w_unet *= max(0, 1 - (|kappa| - kappa_threshold)/scale)

If geometry_invalid AND |kappa| > kappa_threshold:
    w_unet = 0
```

**Fused State:**
```
cte_fused = (1 - w_unet)*cte_wp + w_unet*cte_lane
psi_fused = (1 - w_unet)*psi_wp + w_unet*psi_lane
kappa_fused = (1 - w_unet)*kappa_wp + w_unet*kappa_lane
```

### MPC Formulation

**State Vector:**
```
x = [x, y, psi, v]^T
```

**Control Vector:**
```
u = [delta, a]^T
```

**Kinematic Bicycle Model:**
```
dx/dt = v*cos(psi)
dy/dt = v*sin(psi)
dpsi/dt = (v/L)*tan(delta)
dv/dt = a
```

**Cost Function:**
```
J = SUM(k=0 to N-1) [
    w_cte*cte^2 
    + w_psi*psi^2 
    + w_v*(v - v_ref)^2 
    + w_delta*delta^2 
    + w_a*a^2
    + w_d_delta*(delta_k - delta_{k-1})^2
]
```

**Constraints:**
```
|delta| <= 0.7 rad
|d_delta/dt| <= 0.3 rad/s
a_min <= a <= a_max
```

---

## Performance Specifications

| Component | Specification |
|-----------|--------------|
| **Camera Resolution** | 320x240 RGB |
| **UNet Inference** | ~15-20 ms (CUDA) |
| **BEV Transform** | ~3-5 ms |
| **Polynomial Fitting** | ~2-3 ms |
| **MPC Solve** | ~8-15 ms (N=15) |
| **Total Latency** | ~30-50 ms |
| **Control Frequency** | 20-30 Hz |
| **Lookahead Distance** | 30 m |
| **Prediction Horizon** | 1.5 s (N=15, dt=0.1) |

---

## System Parameters

### Perception
- **BEV Dimensions**: 450x320 pixels
- **BEV Coverage**: 30m x 16m (longitudinal x lateral)
- **Sliding Windows**: N=12, margin=60px
- **Polynomial Order**: 2nd degree
- **Confidence Threshold**: 0.3-0.8 (adaptive)

### Control
- **MPC Horizon**: N=8-15 (adaptive)
- **Time Step**: dt=0.1 s
- **Wheelbase**: L=2.875 m (Tesla Model 3)
- **Max Steering**: delta_max=0.7 rad (approx 40 deg)
- **Max Steer Rate**: 0.3 rad/s

### Fusion
- **Base Lane Weight**: 0.4 (adaptive)
- **Confidence Low**: theta_low=0.3
- **Confidence High**: theta_high=0.8
- **Curvature Threshold**: kappa_threshold=0.03 rad/m

---

## References

1. Lane Detection: Sliding Window + Kalman Tracking (Peter Moran's approach)
2. BEV Transform: Inverse Perspective Mapping (IPM)
3. MPC: "Weight Adaptive Path Tracking Control for Autonomous Vehicles"
4. Fusion: Confidence-based sensor fusion with geometric validation

---

**Document Version:** 1.0  
**Last Updated:** 2026-03-04  
**System:** CARLA 0.9.16 + UNet + Nonlinear MPC
# Workflow & System Design — หลักการ QA/QC (Senior AI & Autonomous Driving)

เอกสารนี้อธิบาย **workflow ระบบ LKA** และ **system design** ของ `carla_mpc_classical` โดยใช้ **QA/QC เป็นหลัก** — ทุก stage มีเกณฑ์ตรวจสอบ ชัดเจน วัดได้ และผ่าน gate ก่อนส่งต่อ

---

## 1. หลักการออกแบบ (Design Principles)

| หลักการ | ความหมายในโปรเจกต์ |
|--------|----------------------|
| **QA/QC เป็นหลัก** | ทุก stage มี input/output ชัดเจน มี validation gate และ metric ที่วัดได้ |
| **Single source of truth** | State (cte_m, heading_rad, curvature) มาจาก stage เดียว (fusion) ใช้ทั้ง reference path และ MPC |
| **Graceful degradation** | Perception ล้ม → ใช้ waypoint; MPC ล้ม → ใช้ fallback P-control; ไม่ crash |
| **Latency awareness** | Perception thread vs control thread แยก; 10 Hz control, ไม่ block บน inference |
| **Observability** | ทุกจุดสำคัญมี log / metric / mode (WP_PRIMARY, WP+UNET_CENTER, LANE+MPC) |

---

## 2. Workflow แบบ Stage + QA Gate

```
┌─────────────────────────────────────────────────────────────────────────────┐
│  PRE-FLIGHT QA (ก่อนรัน)                                                     │
│  ✓ Model file มีอยู่  ✓ CARLA port 2000  ✓ Imports (perception, control, safety) │
│  → ไม่ผ่าน = ไม่รัน  (run_adas_full.preflight)                               │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 1: PERCEPTION (Camera → Lane Mask)                                    │
│  Input:  RGB (H×W×3)                                                        │
│  Output: binary mask (H×W), confidence ∈ [0,1]                               │
│  QC:     mask quality (pixel count, strip continuity); confidence ≥ threshold │
│  Gate:   invalid → geometry_valid=False; low conf → waypoint_only / WP_PRIMARY │
│  Code:   perception/lane_detector.py, lane_trajectory._lane_detection        │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 2: GEOMETRY (Mask → Lane State)                                       │
│  Input:  mask, BEV warp params                                               │
│  Output: (cte_m, heading_rad, curvature), left/right coeffs, center coeffs   │
│  QC:     MIN_POINTS_POLY, outlier rejection (RANSAC-style in _fit_poly_robust) │
│  Gate:   poly fit fail → mirror from other side / Kalman predict; mask_quality invalid → geometry_valid=False │
│  Code:   perception/lane_trajectory.py (BEV, sliding_window_search, polynomial_fit, Kalman) │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 3: FUSION (WP + Lane → Single State)                                  │
│  Input:  wp_state (cte_wp, head_wp, curv_wp), lane state, lane_conf         │
│  Output: (cte_m, head_s, curv_s), mode (WP_PRIMARY | WP+UNET_CENTER | LANE+MPC) │
│  QC:     FUSION_CONF_LOW/HIGH; clip CTE/heading/curvature อยู่ในขอบเขต      │
│  Gate:   conf < LOW → WP only; conf ≥ LOW → blend UNet สำหรับ CTE (จัดกลาง)  │
│  Code:   alg/fusion.apply_fusion, config (WP_CTE_WEIGHT, UNET_CENTER_WEIGHT) │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 4: STATE SMOOTHING (Optional QC for stability)                        │
│  Input:  fused (cte_m, head_s, curv_s)                                      │
│  Output: smoothed state (EMA) ก่อนส่งเข้า MPC                                │
│  QC:     STATE_EMA_ALPHA; ลด jitter ก่อน control                             │
│  Code:   alg/step.py (post-fusion state EMA)                                 │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 5: REFERENCE PATH                                                     │
│  Input:  (cte_m, head_s, curv_s), lookahead_m                               │
│  Output: reference_path [(s_m, lat_m), ...]                                  │
│  QC:     REF_PATH_LOOKAHEAD_M, LOOKAHEAD_MIN_M, LOOKAHEAD_TIME_S             │
│  Code:   alg/reference.get_reference_path, dynamic_lookahead_m               │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 6: CONTROL (MPC)                                                      │
│  Input:  state, reference, v_ref, speed_ms                                   │
│  Output: steer_rad, accel (แล้วแปลงเป็น steer, throttle, brake)             │
│  QC:     solver status (Solve_Succeeded); NaN/Inf check; adaptive weight by confidence │
│  Gate:   solver fail → fallback (ถ้ามี); output clamp ใน SafetyOverride     │
│  Code:   control/lane_mpc.py, alg/step.py                                   │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│  STAGE 7: SAFETY OVERRIDE (QC บังคับ)                                        │
│  Input:  steer, throttle, brake, velocity                                   │
│  Output: clamped steer/throttle/brake; emergency brake ถ้าจำเป็น            │
│  QC:     max_steering_angle, max_speed_kmh; NaN/Inf → replace with safe default │
│  Gate:   ไม่มีข้อยกเว้น — safety override ทำงานเสมอ                         │
│  Code:   safety/safety_override.py                                           │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                                        ▼
                              [CARLA Vehicle Actuation]
```

---

## 3. QA/QC Checklist ต่อ Stage

### 3.1 Pre-flight (ก่อนรัน)

| รายการ | เกณฑ์ | ที่ตรวจ |
|--------|--------|--------|
| Model file | มีอยู่และอ่านได้ | `run_adas_full.check_model` |
| CARLA server | พอร์ต 2000 ตอบ | `run_adas_full.check_carla` |
| Imports | perception, control, safety โหลดได้ | `run_adas_full.check_imports` |

### 3.2 Perception

| รายการ | เกณฑ์ | ที่ตรวจ |
|--------|--------|--------|
| Mask quality | total pixels, strip continuity | `lane_trajectory.check_mask_quality` |
| Confidence | ใช้เทียบ FUSION_CONF_LOW/HIGH | `lane_conf` จาก pipeline |
| Morphology | mask close → full line (ไม่ dashed) | `_lane_detection` (MORPH_CLOSE) |

### 3.3 Geometry

| รายการ | เกณฑ์ | ที่ตรวจ |
|--------|--------|--------|
| Poly fit | MIN_POINTS_POLY, outlier rejection | `_fit_poly_robust`, `polynomial_fit` |
| Fallback | left/right mirror ถ้าฝั่งใด fit ไม่ได้ | `_mirror_coeffs` ใน `polynomial_fit` |
| Kalman | predict เมื่อไม่มี measurement | `KalmanPoly.predict` |
| Curvature | rate limit + EMA | `CurvatureSmoother` |

### 3.4 Fusion

| รายการ | เกณฑ์ | ที่ตรวจ |
|--------|--------|--------|
| Mode | WP_PRIMARY / WP+UNET_CENTER / LANE+MPC | `alg/fusion.apply_fusion` |
| Clipping | CTE, heading, curvature อยู่ในขอบเขต | ใน `apply_fusion` |
| State EMA | ลด jitter ก่อน MPC | `STATE_EMA_ALPHA` ใน `alg/step` |

### 3.5 Control & Safety

| รายการ | เกณฑ์ | ที่ตรวจ |
|--------|--------|--------|
| Solver | IPOPT status (Solve_Succeeded) | `lane_mpc.solve` |
| Output | steer/throttle/brake ไม่มี NaN/Inf | `safety_override` |
| Clamp | steer ≤ max_steering_angle, speed ≤ max_speed_kmh | `safety_override` |

---

## 4. โครงสร้างโมดูล (Mapping กับ Code)

| Layer | โฟลเดอร์/ไฟล์หลัก | หน้าที่ (QA view) |
|-------|---------------------|-------------------|
| Entry | `adas/run.py`, `run_adas_full.py` | Pre-flight QA, เรียก main loop |
| Algorithm | `alg/step.py`, `alg/fusion.py`, `alg/reference.py` | Fusion, state EMA, reference path, เรียก perception + control |
| Perception | `perception/lane_trajectory.py`, `lane_detector.py`, `road_perception.py` | Mask, BEV, poly fit, Kalman, quality check |
| Control | `control/lane_mpc.py` | MPC solve, adaptive weight, solver status |
| Safety | `safety/safety_override.py` | Clamp, NaN check, emergency brake |
| Config | `config.py` | ค่าคงที่ทุก stage (threshold, weight, limit) |

รายละเอียดโฟลเดอร์เต็มดู [STRUCTURE.md](STRUCTURE.md)

---

## 5. Runtime QC และ Observability

- **Mode string:** ทุก frame มี `mode` (WP_PRIMARY, WP+UNET_CENTER, LANE+MPC) → รู้ว่า state มาจาก waypoint หรือ lane หรือผสม
- **Log สรุป:** `f=N spd=... st=... cte=... mode=... fps=...` ทุก 200 frames
- **SafetyOverride log:** เมื่อ steer เกิน limit จะมี WARNING
- **Dashboard:** Pygame/Tk fallback แสดง overlay, BEV, path, telemetry

การเพิ่ม QC ในอนาคต (แนะนำ): บันทึก `mode`, `cte_m`, `solver_status` ลง CSV ต่อ frame แล้ววิเคราะห์ offline (เช่น mean CTE, solver fail rate) ตาม [HOW_TO_COLLECT_AND_VIEW_RESULTS.md](HOW_TO_COLLECT_AND_VIEW_RESULTS.md)

---

## 6. สรุปหลักการ QA/QC

1. **Gate ก่อนส่งต่อ:** แต่ละ stage มีเกณฑ์ผ่าน (mask quality, poly fit, solver success) ถ้าไม่ผ่านใช้ fallback หรือ flag (geometry_valid, waypoint_only)
2. **Metric วัดได้:** confidence, cte_m, mode, solver_status, FPS
3. **Safety ไม่ bypass:** SafetyOverride ทำงานทุก frame; AI/MPC output ต้องผ่าน clamp เสมอ
4. **Config ที่เดียว:** `config.py` เป็น single source สำหรับ threshold และ limit ใช้ทั้ง pipeline และ QC

---

*เอกสารนี้จัดระเบียบ workflow และ system design ตามหลัก Senior AI & Autonomous Driving Engineering โดยใช้ QA/QC เป็นหลัก*
