import cv2
import time
import threading
import requests
import re
import math
from ultralytics import YOLO
import tkinter as tk
from tkinter import ttk, messagebox  # Import messagebox for pop-up messages
from PIL import Image, ImageTk  # Used to display OpenCV images in Tkinter

# --- Configuration ---
CAMERA_ID = "http://192.168.43.1:8080/video"
ESP8266_IP = "192.168.43.171"
ESP8266_PORT = 80
CONNECTION_TIMEOUT = 1

# --- Variables globales ---
target_object = None
is_running = True
last_command = ""
command_lock = threading.Lock()
esp8266_connected = False
current_frame_for_gui = None  # Variable globale pour stocker la dernière image traitée pour la GUI


# --- Contrôle distances ---
MIN_DISTANCE = 0.30
SLOW_DISTANCE = 0.6
MAX_DISTANCE = 1.8

# --- Détection ---
DETECTION_INTERVAL = 0.05
STABLE_DETECTION_THRESHOLD = 1
stable_detection_count = 0
target_reached = False
aligned = False
last_detection_time = 0
DETECTION_TIMEOUT = 2.0

DEBUG_VISUAL = True

# --- Calibration robot ---
WHEEL_RADIUS_CM = 3.25
CM_PER_ROTATION = 2 * math.pi * WHEEL_RADIUS_CM
DEGREES_PER_CM_TURN = 360 / (2 * math.pi * 30)
ROTATION_THRESHOLD_ANGLE = 3.0
ADVANCE_THRESHOLD_CM = 5.0

# --- Constantes issues du code ESP8266 (calibrées par tests physiques) ---
ROBOT_SPEED_CM_PER_SEC = 60.12
MS_PER_DEGREE_TURN = 3.8

# --- Mapping français-anglais (dictionnaire)---
OBJECT_MAPPING = {
    "personne": "person", "voiture": "car", "vélo": "bicycle", "chien": "dog", "chat": "cat",
    "bouteille": "bottle", "portable": "cell phone", "ordinateur": "laptop", "tv": "tv", "télé": "tv",
    "télévision": "tv", "ecran": "tv"
}

# --- Hauteurs réelles estimées en mètres pour chaque objet YOLO ---
OBJECT_HEIGHTS = {
    "person": 1.7,
    "car": 1.5,
    "bicycle": 1.1,
    "dog": 0.5,
    "cat": 0.3,
    "bottle": 0.31,
    "cell phone": 0.15,
    "laptop": 0.25,
    "suitcase": 0.50
}

#  ANALYSE D'UNE COMMANDE EN LANGAGE NATUREL
def parse_natural_language_command(command):
    command = command.lower()
    # Expressions régulières pour trois structures de phrase courantes
    patterns = [
        r"(?:va|aller|roule|rouler|dirige|diriger|avance|avancer)(?:\s+\w+){0,3}\s+(?:vers|\u00e0|au|\u00e0 la|aux|le|la|les|un|une|des)\s+(\w+)",
        r"(?:trouve|trouver|cherche|chercher|détecte|détecter)\s+(?:le|la|les|un|une|des)\s+(\w+)",
        r"(?:suis|suivre)\s+(?:le|la|les|un|une|des)\s+(\w+)"
    ]
    # Chercher un motif qui matche
    for pattern in patterns:
        match = re.search(pattern, command)
        if match:
            target = match.group(1).lower()
            if target in OBJECT_MAPPING:
                return OBJECT_MAPPING[target]
            for en_name in OBJECT_MAPPING.values():
                if target == en_name:
                    return target
    # Recherche plus lâche (mot présent quelque part)
    for fr_name, en_name in OBJECT_MAPPING.items():
        if fr_name in command:
            return en_name
    return None

# CLASSE THREAD-SAFE DE CAPTURES VIDÉO
class VideoStream:
    def __init__(self, src):
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            print(f"Erreur: Impossible d'ouvrir le flux vidéo à l'adresse {src}. Vérifiez l'URL ou la caméra.")
            messagebox.showerror("Erreur Caméra",
                                 f"Impossible d'ouvrir le flux vidéo à l'adresse {src}. Vérifiez l'URL ou la caméra.")
            self.ret = False
            self.frame = None
            self.stopped = True
            return

        self.ret, self.frame = self.cap.read()
        self.stopped = False
        self.lock = threading.Lock()

    def start(self):
        threading.Thread(target=self.update, daemon=True).start()
        return self

    def update(self):
        while not self.stopped:
            ret, frame = self.cap.read()
            with self.lock:
                self.ret = ret
                self.frame = frame
            if not ret:  # Si le flux s'arrête, essayer de le redémarrer
                print("Flux vidéo perdu. Tentative de reconnexion...")
                self.cap.release()
                time.sleep(1)  # Attendre avant de réessayer
                self.cap = cv2.VideoCapture(CAMERA_ID)
                if not self.cap.isOpened():
                    print("Reconnexion échouée.")
                    self.stopped = True  # Arrêter la boucle si reconnexion impossible
                    break

    def read(self):
        with self.lock:
            return self.ret, self.frame

    def stop(self):
        self.stopped = True
        self.cap.release()

#OUTILS ESP8266 : vérif, envoi et threadisation commandes
def check_esp8266_connection():
    global esp8266_connected
    try:
        url = f"http://{ESP8266_IP}:{ESP8266_PORT}/status"
        response = requests.get(url, timeout=CONNECTION_TIMEOUT)
        esp8266_connected = (response.status_code == 200)
        return esp8266_connected
    except:
        esp8266_connected = False
        return False


def send_command_http(command):
    global last_command, esp8266_connected
    with command_lock:
        if command == last_command and command not in ["forward", "slow_forward", "very_slow_forward"]:
            return
        last_command = command
    if not esp8266_connected:
        print("ESP8266 non connecté, commande non envoyée.")
        return
    try:
        url = f"http://{ESP8266_IP}:{ESP8266_PORT}/command?cmd={command}"
        requests.get(url, timeout=CONNECTION_TIMEOUT)
        # print(f"Commande envoyée: {command}") # Pour le debug
    except Exception as e:
        print(f"Erreur d'envoi de commande à l'ESP8266: {e}")
        esp8266_connected = False  # Indiquer que la connexion est perdue


def send_command(command):
    threading.Thread(target=send_command_http, args=(command,), daemon=True).start()

#CALCUL DE L’ANGLE, DE LA DISTANCE ET ASSISTANTS GÉOMÉTRIQUES
def estimate_angle(center_x, frame_width, fov_degrees=62.5):
    frame_center_x = frame_width / 2
    dx_pixels = center_x - frame_center_x
    proportion = dx_pixels / frame_width
    angle = proportion * fov_degrees
    return angle


def get_focal_length_px(frame_width, sensor_width_mm=4.14, focal_mm=3.6):
    return (focal_mm * frame_width) / sensor_width_mm


def calculate_distance(box_height_px, cls_name, frame_width):
    if box_height_px <= 0:
        return float('inf')
    focal_length_px = get_focal_length_px(frame_width)
    real_height_m = OBJECT_HEIGHTS.get(cls_name.lower(), 0.31)
    return max(MIN_DISTANCE * 0.8, min((focal_length_px * real_height_m) / box_height_px, MAX_DISTANCE))


def get_distance_from_hcsr04():
    global esp8266_connected
    if not esp8266_connected:
        return None
    try:
        response = requests.get(f"http://{ESP8266_IP}:{ESP8266_PORT}/distance",
                                timeout=0.5)  # Temps court pour ne pas bloquer
        if response.status_code == 200:
            return float(response.text.strip())
    except:
        # print("Erreur lecture HC-SR04") # Décommenter pour debug
        pass
    return None

# 5) LOGIQUE D’ALIGNEMENT ET D’APPROCHE DU ROBOT
def navigate_and_control(target_center_x, target_distance_m, frame_width):
    """
    Aligne puis fait avancer le robot - Version simplifiée et robuste
    """
    global target_reached, aligned

    # --- Paramètres réglables ---
    ALIGNMENT_ANGLE_THRESHOLD = 6.0  # ° tolérance d’alignement initial
    HCSR04_STOP_THRESHOLD_CM = 10  # cm pour arrêt immédiat
    HCSR04_SLOWDOWN_THRESHOLD_CM = 40  # cm pour passer en très lent
    YOLO_APPROACH_THRESHOLD_M = 0.2  # m : on s'arrête si YOLO estime < seuil

    # --- 1. ALIGNEMENT ---
    angle = estimate_angle(target_center_x, frame_width)
    abs_ang = abs(angle)

    if not aligned:
        if abs_ang > ALIGNMENT_ANGLE_THRESHOLD:
            direction = "rotate_right" if angle > 0 else "rotate_left"
            angle_to_send = max(4, min(int(abs_ang), 20))
            send_command(f"{direction}?angle={angle_to_send}")
            return f"ROTATION {direction} {angle_to_send}°"
        else:
            aligned = True
            target_reached = False
            return "ALIGNEMENT TERMINÉ - DÉBUT APPROCHE"

    # --- 2. APPROCHE (seulement si aligné) ---
    if aligned and not target_reached:
        # Vérifier si on doit réaligner (angle trop grand)
        if abs_ang > ALIGNMENT_ANGLE_THRESHOLD * 2:  # Plus de tolérance pour éviter oscillations
            aligned = False
            return "RÉALIGNEMENT NÉCESSAIRE"

        dist_cm = get_distance_from_hcsr04()
        print(f"[DEBUG] Distance HC-SR04 : {dist_cm:.1f} cm")

        # 2-A. Capteur fiable
        if dist_cm is not None and 5 < dist_cm < 250:
            if dist_cm > HCSR04_SLOWDOWN_THRESHOLD_CM:
                send_command("forward")
                return f"APPROCHE rapide {dist_cm:.0f} cm"
            elif dist_cm > HCSR04_STOP_THRESHOLD_CM:
                send_command("very_slow_forward")
                return f"APPROCHE lente {dist_cm:.0f} cm"
            else:
                send_command("stop")
                target_reached = True
                return "🏁 CIBLE ATTEINTE (HC-SR04)"

        # 2-B. Capteur indisponible → YOLO
        if target_distance_m > YOLO_APPROACH_THRESHOLD_M:
            send_command("very_slow_forward")
            return f"APPROCHE YOLO {target_distance_m:.2f} m"
        else:
            send_command("stop")
            target_reached = True
            return "🏁 CIBLE ATTEINTE (YOLO)"

    return "EN ATTENTE"

# BOUCLE PRINCIPALE DE DÉTECTION (THREAD)
def object_detection_loop():
    global target_object, is_running, last_detection_time, current_frame_for_gui, aligned, target_reached, target_object_display

    model = YOLO("yolov8n.pt")
    vs = VideoStream(CAMERA_ID).start()
    time.sleep(1)  # Attendre que le flux vidéo se stabilise

    if not vs.ret and vs.stopped:  # Si la caméra n'a pas pu démarrer
        is_running = False
        return

    while is_running:
        ret, frame = vs.read()
        if not ret or frame is None:
            time.sleep(0.05)
            continue

        h, w = frame.shape[:2]
        now = time.time()

        # Traitement YOLO à chaque frame (suppression de l'interval)
        results = model(frame, verbose=False)[0]
        boxes = results.boxes

        def class_color(cls_name):
            return (0, 255, 255)  # Jaune-cyan pour les détections standards

        all_detections = []
        if boxes is not None:
            for box in boxes:
                cls_id = int(box.cls[0])
                cls_name = model.names[cls_id]
                conf = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                box_h = y2 - y1
                if box_h < 20:  # Filtrer les très petites détections
                    continue
                dist = calculate_distance(box_h, cls_name, w)
                center_x = (x1 + x2) / 2
                all_detections.append((cls_name, conf, (x1, y1, x2, y2), dist, center_x))

        # Dessiner toutes les détections
        for cls_name, conf, (x1, y1, x2, y2), dist, cx in all_detections:
            col = class_color(cls_name)
            thickness = 1
            # Si c'est l'objet cible, le dessiner plus épais
            if target_object and cls_name.lower() == target_object.lower():
                thickness = 3
                col = (0, 255, 0)  # Vert pour la cible

            cv2.rectangle(frame, (x1, y1), (x2, y2), col, thickness)
            label = f"{cls_name} {conf * 100:.1f}%"
            cv2.putText(frame, label, (x1, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
            cv2.putText(frame, f"{dist:.2f} m", (x1, y2 + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)

        # Logique de navigation si une cible est définie
        if target_object:
            target_object_display.set(target_object)  # Mettre à jour la GUI
            filtered = [d for d in all_detections if d[0].lower() == target_object.lower()]
            if filtered:
                best = sorted(filtered, key=lambda d: d[3])[0]  # Choisir le plus proche
                last_detection_time = now  # Rafraîchir le timestamp global si cible détectée

                # Mettre en surbrillance la "best" détection
                x1, y1, x2, y2 = best[2]
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 3)  # Rouge plus épais

                status = navigate_and_control(best[4], best[3], w)
                cv2.putText(frame, f"Status: {status}", (10, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                cv2.putText(frame, f"Distance Cible: {best[3]:.2f} m", (10, h - 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 0), 2)
                current_status_message.set(status)
            else:
                # Cible définie mais non trouvée
                aligned = False  # On perd la cible → réalignement obligatoire si retrouvée
                target_reached = False
                send_command("stop")  # Arrêter si la cible est perdue
                status = "CIBLE PERDUE"
                current_status_message.set(status)
                cv2.putText(frame, f"Status: {status}", (10, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        else:
            # Pas de cible définie
            cv2.putText(frame, f"Cible : {target_object_display.get()}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 255), 2)
            current_status_message.set("En attente de cible...")
            send_command("stop")  # S'assurer que le robot est à l'arrêt sans cible

        # Mettre à jour l'image pour la GUI
        current_frame_for_gui = frame.copy()

        # Petite pause pour éviter de surcharger le système
        time.sleep(0.01)

    vs.stop()
    print("Boucle de détection terminée.")

# -----------------------------------------------------------
# FONCTIONS D'INTERFACE GRAPHIQUE TKINTER
# -----------------------------------------------------------
#   • update_gui_frame() : rafraîchit l’image vidéo dans le Label
#   • set_target_from_entry() : cible ↔ champ texte
#   • process_natural_language_command() : interprète phrase libre
#   • on_closing() : fermeture propre (stop robot + threads)
#   • main_gui() : construit la fenêtre, lance les threads
# -----------------------------------------------------------
def update_gui_frame(video_label, root):
    """
    Met à jour l'image affichée dans la GUI et planifie la prochaine mise à jour.
    """
    global current_frame_for_gui, photo_image_ref  # Garder une référence pour éviter le garbage collection

    if current_frame_for_gui is not None:
        # Convertir l'image OpenCV (BGR) en RGB
        cv2_image = cv2.cvtColor(current_frame_for_gui, cv2.COLOR_BGR2RGB)

        # Redimensionner l'image si elle est trop grande pour la fenêtre
        # Ajustez ces valeurs selon la taille souhaitée de votre fenêtre vidéo
        max_display_width = 800
        max_display_height = 600

        h, w, _ = cv2_image.shape
        if w > max_display_width or h > max_display_height:
            scale = min(max_display_width / w, max_display_height / h)
            new_w = int(w * scale)
            new_h = int(h * scale)
            cv2_image = cv2.resize(cv2_image, (new_w, new_h), interpolation=cv2.INTER_AREA)

        # Convertir en format compatible Tkinter
        img = Image.fromarray(cv2_image)
        photo_image = ImageTk.PhotoImage(image=img)

        video_label.config(image=photo_image)
        video_label.image = photo_image  # Important: Garder une référence pour éviter la suppression par le garbage collector
        photo_image_ref = photo_image  # Aussi stocker dans une variable globale si video_label est réutilisé

    # Planifier la prochaine mise à jour (environ 30 images par seconde)
    root.after(33, lambda: update_gui_frame(video_label, root))


def set_target_from_entry(entry_widget):
    global target_object, aligned, target_reached
    obj = entry_widget.get().lower().strip()
    if obj:
        target_object = OBJECT_MAPPING.get(obj, obj)
        target_object_display.set(target_object)
        aligned = False  # Réinitialiser l'alignement quand la cible change
        target_reached = False
        print(f"Cible définie: {target_object}")
    else:
        target_object = None
        target_object_display.set("Non définie")
        send_command("stop")  # Arrêter le robot si la cible est effacée
        print("Cible réinitialisée.")


def process_natural_language_command(entry_widget):
    global target_object, aligned, target_reached
    cmd = entry_widget.get().strip()
    if cmd:
        obj_detected = parse_natural_language_command(cmd)
        if obj_detected:
            target_object = obj_detected
            target_object_display.set(target_object)
            aligned = False  # Réinitialiser l'alignement
            target_reached = False
            print(f"Cible définie par commande naturelle: {obj_detected}")
        else:
            messagebox.showwarning("Commande non reconnue", "L'objet n'a pas été reconnu dans la commande.")
            print("Objet non reconnu dans la commande.")
    else:
        messagebox.showinfo("Commande vide", "Veuillez entrer une commande.")


def on_closing():
    global is_running
    if messagebox.askokcancel("Quitter", "Voulez-vous vraiment quitter ?"):
        is_running = False
        send_command("stop")  # Envoyer un arrêt au robot
        root.destroy()  # Fermer la fenêtre Tkinter


def check_initial_esp_connection(root):
    global esp8266_connected
    if not check_esp8266_connection():
        response = messagebox.askyesno(
            "Connexion ESP8266",
            "ESP8266 non connecté. Voulez-vous continuer sans contrôle robot ?"
        )
        if not response:
            root.destroy()
            return False
    return True


#CONSTRUCTION DE LA FENÊTRE ET LANCEMENT DU PROGRAMME
def main_gui():
    global root, target_object_display, current_status_message

    root = tk.Tk()
    root.title("Robot de Suivi d'Objets")
    root.geometry("1000x800")

    # Centrer la fenêtre sur l'écran
    root.update_idletasks()
    screen_width = root.winfo_screenwidth()
    screen_height = root.winfo_screenheight()
    x = (screen_width // 2) - (1000 // 2)
    y = (screen_height // 2) - (800 // 2)
    root.geometry(f"1000x800+{x}+{y}")

    root.protocol("WM_DELETE_WINDOW", on_closing)  # Gérer la fermeture de la fenêtre

    # Initialiser les StringVar après tk.Tk()
    current_status_message = tk.StringVar(value="Démarrage...")
    target_object_display = tk.StringVar(value="Non définie")

    # Zone principale avec scroll vertical --- #
    canvas = tk.Canvas(root)
    scrollbar = ttk.Scrollbar(root, orient="vertical", command=canvas.yview)
    scrollable_frame = ttk.Frame(canvas)

    scrollable_frame.bind(
        "<Configure>",
        lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
    )

    canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
    canvas.configure(yscrollcommand=scrollbar.set)

    canvas.pack(side="left", fill="both", expand=True)
    scrollbar.pack(side="right", fill="y")

    # Partie Affichage Vidéo
    video_frame = ttk.LabelFrame(scrollable_frame, text="Flux Vidéo et Détection", padding="10")
    video_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=5)

    video_label = tk.Label(video_frame, bg="black")
    video_label.pack(fill=tk.BOTH, expand=True)

    # Partie Contrôles et Statut
    controls_frame = ttk.LabelFrame(scrollable_frame, text="Contrôles Robot", padding="10")
    controls_frame.pack(side=tk.BOTTOM, fill=tk.X, pady=5)

    # Affichage du statut de la cible
    status_label_frame = ttk.Frame(controls_frame)
    status_label_frame.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))
    ttk.Label(status_label_frame, text="Cible actuelle: ").pack(side=tk.LEFT)
    ttk.Label(status_label_frame, textvariable=target_object_display, foreground="blue",
              font=("Helvetica", 10, "bold")).pack(side=tk.LEFT)
    ttk.Label(status_label_frame, text=" | Statut: ").pack(side=tk.LEFT, padx=(20, 0))
    ttk.Label(status_label_frame, textvariable=current_status_message, foreground="green",
              font=("Helvetica", 10, "bold")).pack(side=tk.LEFT)

    # Zone de définition manuelle de la cible
    target_entry_frame = ttk.Frame(controls_frame)
    target_entry_frame.grid(row=1, column=0, sticky="ew", padx=5, pady=5)
    ttk.Label(target_entry_frame, text="Objet cible:").pack(side=tk.LEFT, padx=5)
    entry_target = ttk.Entry(target_entry_frame, width=30)
    entry_target.pack(side=tk.LEFT, padx=5)
    ttk.Button(target_entry_frame, text="Définir",
               command=lambda: set_target_from_entry(entry_target)).pack(side=tk.LEFT)

    # Zone de commande en langage naturel
    nl_command_frame = ttk.Frame(controls_frame)
    nl_command_frame.grid(row=1, column=1, sticky="ew", padx=5, pady=5)
    ttk.Label(nl_command_frame, text="Commande naturelle:").pack(side=tk.LEFT, padx=5)
    entry_nl_command = ttk.Entry(nl_command_frame, width=30)
    entry_nl_command.pack(side=tk.LEFT, padx=5)
    ttk.Button(nl_command_frame, text="Envoyer",
               command=lambda: process_natural_language_command(entry_nl_command)).pack(side=tk.LEFT)

    # Zone pour d'autres boutons manuels (si nécessaire)
    manual_controls_frame = ttk.Frame(controls_frame)
    manual_controls_frame.grid(row=2, column=0, columnspan=2, sticky="ew", padx=5, pady=(10, 0))

    # Vérification initiale de la connexion ESP8266
    if not check_initial_esp_connection(root):
        return

    # Démarrer la boucle de détection YOLO en thread séparé
    detection_thread = threading.Thread(target=object_detection_loop, daemon=True)
    detection_thread.start()

    # Démarrer l'affichage de la vidéo dans la GUI
    root.after(0, lambda: update_gui_frame(video_label, root))
    root.mainloop()


if __name__ == "__main__":
    main_gui()