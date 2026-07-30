 High-Precision Flight Controller & Attitude Estimation Kernel

A C-based **Software-In-The-Loop (SITL)** real-time flight controller built on **FreeRTOS** and tested on **Debian Linux** using POSIX threads. The system implements multi-task Rate Monotonic Scheduling (RMS), thread-safe inter-process communication (IPC), Complementary Filter sensor fusion, closed-loop PID attitude control, and microsecond-accurate loop jitter profiling.

---

## 📸 Real-Time Telemetry & Jitter Profiling

![SITL Telemetry & Jitter Plot](docs/telemetry_plot.png)

*The plot displays real-time Pitch angle tracking (top), inverse motor thrust response $M_1$ vs $M_2$ (middle), and worst-case execution jitter remaining bounded at $\sim 1.5\text{ ms}$ (bottom).*

---

## 🏛️ System Architecture

The software architecture consists of three concurrent, prioritized FreeRTOS tasks:

| Task Name | Priority | Frequency / Period | Description |
| :--- | :--- | :--- | :--- |
| **`vTaskIMUReadout`** | `4` (Highest) | 500Hz ($2\text{ ms}$) | Simulates high-frequency IMU sensor sampling (Accelerometer & Gyroscope). |
| **`vTaskAttitudePID`** | `3` | $100\text{ Hz}$ ($10\text{ ms}$) | Runs Complementary Filter sensor fusion and discrete PID loop for dynamic motor thrust corrections. |
| **`vTaskTelemetry`** | `1` (Lowest) | $10\text{ Hz}$ ($100\text{ ms}$) | Formats system state into JSON and streams telemetry over POSIX UDP sockets (`127.0.0.1:5555`). |

### Key Hardware & RTOS Features
* **Thread Safety:** Lock-free atomic overwrites via `xQueueOverwrite` for sensor data and mutex protection via `xSemaphoreCreateMutex` for global state.
* **Deterministic Execution:** Uses `vTaskDelayUntil()` to eliminate timing drift across control loops.
* **Networking Bridge:** Asynchronous UDP JSON packet streaming to Python for real-time visualization.

---

## 📂 Repository Structure

```text
├── freertos_kernel/      # FreeRTOS Kernel source & POSIX port
├── include/              # Header files & FreeRTOSConfig.h
├── src/                  # Application source code (main.c)
├── scripts/              # Python real-time UDP plotter
├── docs/                 # Performance plots & system architecture diagrams
├── Makefile              # GCC build configuration
├── .gitignore            # Git exclusion rules
└── README.md             # Project documentation
