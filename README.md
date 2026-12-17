# TurtleBot3 Open House — Public Showcase

ชุดซอร์สโค้ดสำหรับอธิบายโครงงาน TurtleBot3 Burger ที่รับคำสั่งจาก LLM
นำทางด้วย ROS 2/Nav2 และส่งข้อมูลให้ฉาก VR ผ่าน WebSocket

**ชุดนี้ใช้ข้อมูลจำลองสำหรับการแสดงผลงาน ไม่ใช่ชุดตั้งค่าหุ่นจริง**
IP, username และข้อมูลเครือข่ายในโค้ดเป็นตัวอย่าง แผนที่และจุด A/B/C/D เป็นข้อมูลสังเคราะห์
ไม่มีแผนที่สนามจริง ประวัติการเดิน ข้อมูลแบตเตอรี่จริง หรือประวัติการพัฒนาภายใน

## ภาพรวม

```mermaid
flowchart LR
    LLM[LLM / Intent] -->|ROS Action: destination ID| BR[Robot Bridge]
    BR -->|NavigateToPose| NAV[Nav2 + AMCL]
    LDS[LiDAR + Odometry] --> NAV
    NAV -->|velocity pipeline| BOT[TurtleBot3 Burger]
    BOT -->|feedback| LDS
    NAV -->|TF / map / state| VR[VR Bridge]
    VR -->|WebSocket| VIEW[VR Viewer]
    CAM[Camera] --> VLM[VLM Bridge]
    VLM -->|SceneObservation| LLM
```

## ส่วนประกอบ

| โฟลเดอร์ | บทบาท |
|---|---|
| `llm_robot_ws/src/ai_interfaces` | ROS messages และ Action contract |
| `llm_robot_ws/src/robot_bridge` | ตรวจคำสั่ง, จัดการ request ID, ตรวจ readiness, เรียก Nav2 และส่งผลลัพธ์ |
| `tb3_tools` | เปิด/หยุดสแตก, Mapping, ตรวจสุขภาพ, Recovery และตั้งค่าเครือข่าย |
| `vr_bridge_ws/src/vr_bridge` | แปลงสถานะ ROS เป็นข้อมูลสำหรับ WebSocket viewer |
| `vlm_bridge_ws/src/vlm_bridge` | ส่งภาพและรับคำอธิบายฉาก |
| `vlm_bridge_v1` | สคริปต์ VLM ที่ supervisor รุ่นนี้อ้างอิง |
| `maps` | แผนที่สังเคราะห์ 2×2 เมตร และจุด A/B/C/D ตัวอย่าง |

## การทำงานที่สำคัญ

- ใช้ ROS 2 Jazzy, domain 30 และ Fast DDS Discovery Server
- LLM ส่ง destination ID ผ่าน `/guide/navigate`; พิกัดอยู่ฝั่ง Robot Bridge
- `/robot/navigation_state` ต้องมี `ready_for_goal=true` และข้อมูลสดก่อนรับงานใหม่
- ตรวจ LiDAR, Odometry, TF, motor feedback และ lifecycle ของ Nav2
- เก็บผลตาม request ID และป้องกันการส่งงานซ้ำหลังการเชื่อมต่อหลุด
- ชุด startup รอ initial pose ก่อนเปิด navigation
- ค่าเริ่มต้นของ startup ไม่ส่ง Goal และไม่เปิดมอเตอร์อัตโนมัติ

ตัวอย่างข้อมูลที่ใช้โชว์:

```yaml
phase: READY
ready_for_goal: true
request_id: demo-request-001
destination_id: A
```

ตัวอย่างนี้เป็นข้อมูลอธิบายสัญญาการเชื่อมต่อ ไม่ใช่สถานะของหุ่นจริง

## ใช้งานเป็นต้นแบบ

ต้องเตรียม Ubuntu 24.04, ROS 2 Jazzy และ dependencies ตาม `package.xml`
โครงสร้างสคริปต์เดิมคาดว่า workspace, `maps` และ `tb3_tools` อยู่ใต้ `$HOME`
ตรวจ path, hostname, SSH host key, network profile และขนาดตัวหุ่นให้ตรงเครื่องก่อน deploy
ชื่อ `robot`, IP ในช่วง `192.0.2.0/24` และ `100.64.0.x` เป็น placeholder ห้ามใช้แทนค่าจริงโดยไม่ตรวจ

ตัวอย่าง build เฉพาะ ROS interfaces และ Robot Bridge:

```bash
source /opt/ros/jazzy/setup.bash
cd llm_robot_ws
colcon build --symlink-install
```

คำสั่งปฏิบัติงานหลักของระบบเดิม ได้แก่ `status`, `doctor`, `start navigation`, `recover` และ `stop`
การ clone โค้ดไม่ติดตั้งแพ็กเกจ ไม่เชื่อมต่อหุ่น และไม่เริ่มการเคลื่อนที่เอง

## สถานะการทดสอบและข้อจำกัด

มี unit tests และเครื่องมือทดสอบ lifecycle แบบจำลองอยู่ในซอร์ส
ไม่ได้ทดสอบการเคลื่อนที่จริงด้วยแผนที่สังเคราะห์ของชุด public นี้
เคยพบ Nav2 composition container เกิด segmentation fault หลัง heartbeat timeout
การตรวจจับ container exit ช่วยแจ้งการล้มได้ แต่ยังไม่ใช่หลักฐานว่าแก้สาเหตุภายใน Nav2 สำเร็จ
RViz บน VMware เคยมีปัญหา GLSL/shutdown จึงมีตัวเลือก software rendering ใน supervisor

## สิทธิ์และความเป็นส่วนตัว

ไม่มี SSH keys, API keys, Wi-Fi passwords, `.env`, packet capture, runtime logs,
ฐานข้อมูลคำสั่ง, ภาพกล้อง หรือไฟล์เอกสารภายในในชุดแสดงผลงาน
ไม่ได้นำ Git history จาก repository ภายในมาใช้

ยังไม่ได้กำหนด license รวมใหม่สำหรับโครงการนี้
คงคำประกาศ copyright/license ที่มีอยู่ในแต่ละส่วน และใช้ dependencies ตามสิทธิ์ของต้นทาง
