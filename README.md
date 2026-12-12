# FOSSBot Control Interface

Interfejs do sterowania robotem mobilnym **FOSSBot** w **ROS 2 Jazzy**. Robotem można sterować na dwa sposoby:

- **kliknięciem** w oknie z obrazem z kamery robota: klik nad środkiem okna to jazda do przodu, pod środkiem do tyłu,
- **gestami dłoni** pokazywanymi do kamery laptopa: dwa gesty uruchamiają obrót robota o 360° w lewo lub w prawo.

Trzecie okno to **dashboard**, który na żywo pokazuje prędkość liniową i trajektorię robota.

Projekt na przedmiot *Wprowadzenie do robotyki* (Politechnika Poznańska). Działa w symulatorze Gazebo (FOSSBotEduSim) i na prawdziwym robocie, bo oba publikują te same topiki (`/cmd_vel`, `/odom`, `/camera/image_raw`).

![Demo](docs/demo.gif)

## Funkcje

| Funkcja | Opis |
|---|---|
| Sterowanie kliknięciem | Klik nad żółtą linią: jazda do przodu, pod linią: do tyłu, przez `move_duration` sekund |
| Gesty | Trzy palce (wskazujący, środkowy, serdeczny): obrót 360° w lewo. Gest „rogi” (wskazujący i mały): obrót 360° w prawo. Otwarta dłoń: przerwanie obrotu |
| Obrót w pętli zamkniętej | Kąt obrotu liczony z odometrii (`/odom`), a nie z czasu, więc robot kończy obrót po 360° niezależnie od prędkości symulacji |
| Dashboard | Wykres prędkości liniowej z ostatnich sekund i trajektoria XY z pozycją startu i aktualną pozycją robota |
| Launch i parametry | Jeden plik launch uruchamia wszystkie węzły, wartości parametrów są w `config/params.yaml` |
| Docker Compose | Dwa kontenery: sterowniki (symulator i kamera) oraz węzły interfejsu |

## Architektura

```mermaid
flowchart LR
    subgraph drivers [Kontener 1: sterowniki]
        sim[Symulator Gazebo]
        cam[usb_cam]
    end
    subgraph interface [Kontener 2: interfejs]
        click[click_teleop]
        dash[dashboard]
        gest[gesture_control]
    end
    sim -- /camera/image_raw --> click
    sim -- /odom --> dash
    sim -- /odom --> gest
    cam -- /user_cam/image_raw --> gest
    click -- /cmd_vel --> sim
    gest -- /cmd_vel --> sim
```
Graf z działającego systemu (`rqt_graph`):

![rqt_graph](docs/rqt_graph.png)

| Węzeł | Subskrybuje | Publikuje |
|---|---|---|
| `click_teleop` | `/camera/image_raw` | `/cmd_vel` |
| `dashboard` | `/odom` | nic |
| `gesture_control` | `/user_cam/image_raw`, `/odom` | `/cmd_vel` |

Węzły sterujące publikują `/cmd_vel` z częstotliwością 20 Hz tylko w trakcie ruchu, na koniec wysyłają przez 0,5 s zerową prędkość, a potem milkną. Dzięki temu nie zagłuszają się nawzajem.

## Wymagania

- Ubuntu z Dockerem
- Środowisko z laboratorium: folder `FOSSBotEduSim` z obrazem Dockera `ros2_fossbot_edu` i zbudowanym workspace `ws_fossbot`
- Kamera internetowa (`/dev/video0`) do sterowania gestami

## Instalacja

Repozytorium klonujemy do workspace symulatora:

```bash
cd ~/Projekty/Lab_5/FOSSBotEduSim/ws_fossbot/src
git clone https://github.com/wiktor77887-bit/fossbot-control-interface.git
```

Jeśli workspace symulatora nie jest jeszcze zbudowany, budujemy go raz w kontenerze z laboratorium:

```bash
cd /fossbot_ros2/ws_fossbot
colcon build
```

## Uruchomienie: Docker Compose (zalecane)

Jedna komenda uruchamia oba kontenery. Przy pierwszym uruchomieniu budowanie obrazów trwa kilka minut (instalacja MediaPipe i pobranie modelu dłoni).

```bash
xhost +local:docker
cd ~/Projekty/Lab_5/FOSSBotEduSim/ws_fossbot/src/fossbot-control-interface
docker compose up --build
```

Otworzą się: Gazebo, RViz, okno kliknięć, dashboard i okno gestów.

Zatrzymanie: `Ctrl+C`, a potem:

```bash
docker compose down
```

`xhost +local:docker` trzeba wpisać po każdym zalogowaniu do systemu. Pozwala kontenerom wyświetlać okna na ekranie.

## Uruchomienie: ręcznie, w kontenerze z laboratorium

Przydatne przy zmianach w kodzie. W kontenerze trzeba doinstalować `usb_cam` i MediaPipe oraz pobrać model dłoni:

```bash
apt update && apt install -y ros-jazzy-usb-cam
python3 -m pip install --break-system-packages --ignore-installed mediapipe
mkdir -p /fossbot_ros2/ws_fossbot/models
wget -O /fossbot_ros2/ws_fossbot/models/hand_landmarker.task \
    https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
```

Budowanie paczki:

```bash
cd /fossbot_ros2/ws_fossbot
colcon build --packages-select fossbot_control_interface --symlink-install
source install/setup.bash
```

Każdy z poniższych punktów w osobnym terminalu kontenera (po `source install/setup.bash`):

```bash
# 1. Symulator
ros2 launch fossbot_educational_description single.launch.py world:=simple_shapes.sdf

# 2. Kamera laptopa
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/user_cam -p pixel_format:=yuyv2rgb

# 3. Interfejs (wszystkie trzy węzły)
ros2 launch fossbot_control_interface interface.launch.py
```

## Sterowanie

| Akcja | Efekt |
|---|---|
| Klik nad żółtą linią | Jazda do przodu przez `move_duration` s |
| Klik pod żółtą linią | Jazda do tyłu przez `move_duration` s |
| Trzy palce (trzymać ok. 0,5 s) | Obrót o 360° w lewo |
| Gest „rogi” (trzymać ok. 0,5 s) | Obrót o 360° w prawo |
| Otwarta dłoń w trakcie obrotu | Natychmiastowe zatrzymanie |

Gest musi być widoczny przez `hold_frames` kolejnych klatek i uruchamia obrót tylko raz. W trakcie obrotu nowe gesty są ignorowane, z wyjątkiem otwartej dłoni.

## Parametry

Plik `fossbot_control_interface/config/params.yaml`.

| Węzeł | Parametr | Domyślnie | Opis |
|---|---|---|---|
| `click_teleop` | `max_speed` | `0.1` | Prędkość jazdy [m/s] |
| `click_teleop` | `move_duration` | `1.0` | Czas jazdy po jednym kliknięciu [s] |
| `click_teleop` | `publish_rate` | `20.0` | Częstotliwość publikowania `/cmd_vel` [Hz] |
| `click_teleop` | `image_topic` | `/camera/image_raw` | Obraz wyświetlany w oknie |
| `dashboard` | `history` | `20.0` | Ile ostatnich sekund pokazuje wykres prędkości |
| `dashboard` | `plot_speed_limit` | `0.25` | Zakres osi prędkości [m/s] |
| `dashboard` | `plot_min_range` | `1.0` | Minimalny rozmiar widoku trajektorii [m] |
| `gesture_control` | `image_topic` | `/user_cam/image_raw` | Obraz z kamery laptopa |
| `gesture_control` | `model_path` | `/fossbot_ros2/ws_fossbot/models/hand_landmarker.task` | Model MediaPipe |
| `gesture_control` | `finger_ratio` | `1.2` | Próg uznania palca za wyprostowany |
| `gesture_control` | `hold_frames` | `5` | Ile kolejnych klatek musi trwać gest |
| `gesture_control` | `angular_speed` | `0.8` | Prędkość obrotu [rad/s] |
| `gesture_control` | `publish_rate` | `20.0` | Częstotliwość publikowania `/cmd_vel` [Hz] |

Wartości zmiennoprzecinkowe trzeba wpisywać z kropką (`20.0`, a nie `20`), bo inaczej węzeł nie wystartuje.

## Jak działa rozpoznawanie gestów

1. MediaPipe znajduje na obrazie dłoń i zwraca 21 punktów (nadgarstek i stawy palców).
2. Palec jest uznany za wyprostowany, gdy jego czubek jest dalej od nadgarstka niż `finger_ratio` × odległość środkowego stawu od nadgarstka. Porównujemy odległości, więc działa to przy każdym obrocie dłoni.
3. Układ czterech palców (wskazujący, środkowy, serdeczny, mały) jest szukany w słowniku gestów.

## Jak działa obrót o 360°

Kąt robota (yaw) jest odczytywany z odometrii. Ponieważ yaw przeskakuje z +180° na −180°, sumujemy małe zmiany kąta między kolejnymi odczytami, każdą sprowadzoną do zakresu od −180° do +180°. Obrót kończy się, gdy suma osiągnie 360°. Taki pomiar działa poprawnie niezależnie od tego, jak szybko działa symulator.

## Struktura repozytorium

```
fossbot-control-interface/
├── compose.yaml                       # dwa kontenery: drivers i interface
├── docker/
│   ├── Dockerfile                     # obraz węzłów interfejsu (MediaPipe, model, paczka)
│   ├── Dockerfile.drivers             # obraz sterowników (usb_cam)
│   └── drivers.launch.py              # symulator i kamera w kontenerze sterowników
└── fossbot_control_interface/         # paczka ROS 2
    ├── config/params.yaml             # parametry węzłów
    ├── launch/interface.launch.py     # uruchamia wszystkie węzły
    ├── fossbot_control_interface/
    │   ├── click_teleop.py            # sterowanie kliknięciem
    │   ├── dashboard.py               # wykresy na żywo
    │   ├── gesture_control.py         # gesty i obrót o 360°
    │   └── image_utils.py             # konwersja sensor_msgs/Image na obraz OpenCV
    ├── package.xml
    └── setup.py
```

## Autorzy

- Wojciech Frontczak
- Wiktor Cemel

## Licencja

MIT, zobacz plik [LICENSE](LICENSE).
