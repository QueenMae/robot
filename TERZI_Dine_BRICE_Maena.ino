#include <AFMotor.h>
 
/* ==================== PARAMÈTRES (modifiables) ==================== */
const int SEUIL_OBSTACLE_CM = 25;   // Obstacle proche -> stop + rotation
const int SEUIL_ANTICIP_CM  = 45;   // Obstacle lointain -> arc progressif
const int SEUIL_DEGAGE_CM   = 40;   // Hystérésis : on repart au-dessus
const int VITESSE_AVANCE    = 120;  // Vitesse de croisière (0-255)
const int VITESSE_ROTATION  = 140;  // Vitesse pendant les rotations
const int VITESSE_ARC_LENT  = 60;   // Roue intérieure pendant un arc
const int CORRECTION_DROIT  = 15;   // Compense le moteur droit plus faible
const int PAS_ROTATION_MS   = 150;  // Durée d'un pas de rotation
const int MAX_PAS_ROTATION  = 12;   // 1 tour max avant de reculer
const int DUREE_RECUL_MS    = 600;  // Recul en cul de sac
const long TIMEOUT_ECHO_US  = 25000; // Timeout écho (~4 m)
const int PANNES_MAX        = 5;    // Timeouts consécutifs -> capteur HS
 
/* ==================== BROCHES ET MOTEURS ==================== */
const int TRIG[2] = {A0, A2};       // 0 = gauche, 1 = droit
const int ECHO[2] = {A1, A3};
AF_DCMotor moteurGauche(1);         // Bornier M1
AF_DCMotor moteurDroit(2);          // Bornier M2
 
/* ==================== ÉTAT GLOBAL ==================== */
char derniereDirection = 'D';       // Anti-oscillation gauche-droite
int  pannes[2]    = {0, 0};         // Timeouts consécutifs par capteur
bool capteurOK[2] = {true, true};   // false = capteur déclaré HS
 
/* setup() — Rôle : init port série, broches capteurs et moteurs. */
void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 2; i++) {
    pinMode(TRIG[i], OUTPUT);
    pinMode(ECHO[i], INPUT);
  }
  reglerVitesse(VITESSE_AVANCE);
  arreter();
  Serial.println("Robot pret.");
}
 
/* reglerVitesse(v) — Rôle : applique la vitesse aux deux moteurs, avec
 * une correction sur le droit qui pousse moins fort que le gauche. */
void reglerVitesse(int v) {
  moteurGauche.setSpeed(v);
  moteurDroit.setSpeed(min(v + CORRECTION_DROIT, 255));
}
 
/* mesurerDistance(i) — Rôle : impulsion ultrason sur le capteur i,
 * retourne la distance en cm, ou 400 si timeout (pas d'écho). */
long mesurerDistance(int i) {
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  long duree = pulseIn(ECHO[i], HIGH, TIMEOUT_ECHO_US);
  return (duree == 0) ? 400 : duree / 58;
}
 
/* mesureCapteur(i) — Rôle (bonus) : médiane de 3 mesures (anti-bruit)
 * + comptage des timeouts consécutifs pour détecter un capteur HS. */
long mesureCapteur(int i) {
  long m[3];
  for (int k = 0; k < 3; k++) { m[k] = mesurerDistance(i); delay(5); }
  if (m[0] > m[1]) { long t = m[0]; m[0] = m[1]; m[1] = t; }
  if (m[1] > m[2]) { long t = m[1]; m[1] = m[2]; m[2] = t; }
  if (m[0] > m[1]) { long t = m[0]; m[0] = m[1]; m[1] = t; }
  if (m[1] >= 400) {                      // 3 mesures en timeout
    if (++pannes[i] >= PANNES_MAX && capteurOK[i]) {
      capteurOK[i] = false;               // Capteur déclaré défaillant
      Serial.print("!! Capteur "); Serial.print(i == 0 ? "GAUCHE" : "DROIT");
      Serial.println(" HS -> mode degrade");
    }
  } else { pannes[i] = 0; capteurOK[i] = true; }
  return m[1];
}
 
/* NB : moteur droit câblé à l'envers sur M2 -> commandes inversées. */
/* avancer() — Rôle : marche avant en ligne droite. */
void avancer() { moteurGauche.run(FORWARD);  moteurDroit.run(BACKWARD); }
/* reculer() — Rôle : marche arrière en ligne droite. */
void reculer() { moteurGauche.run(BACKWARD); moteurDroit.run(FORWARD); }
/* tournerDroite() — Rôle : rotation sur place vers la droite. */
void tournerDroite() { moteurGauche.run(FORWARD);  moteurDroit.run(FORWARD); }
/* tournerGauche() — Rôle : rotation sur place vers la gauche. */
void tournerGauche() { moteurGauche.run(BACKWARD); moteurDroit.run(BACKWARD); }
/* arreter() — Rôle : stoppe les deux moteurs. */
void arreter() { moteurGauche.run(RELEASE);  moteurDroit.run(RELEASE); }
 
/* arc(sens) — Rôle (bonus) : virage progressif en arc de cercle, la roue
 * intérieure ralentit et l'extérieure garde sa vitesse de croisière. */
void arc(char sens) {
  if (sens == 'D') {                       // Arc vers la droite
    moteurGauche.setSpeed(VITESSE_AVANCE); // Roue extérieure : normale
    moteurDroit.setSpeed(VITESSE_ARC_LENT);
  } else {                                 // Arc vers la gauche
    moteurGauche.setSpeed(VITESSE_ARC_LENT);
    moteurDroit.setSpeed(min(VITESSE_AVANCE + CORRECTION_DROIT, 255));
  }
  avancer();
}
 
/* afficherEtat(dG,dD,action) — Rôle : affiche distances + action (série). */
void afficherEtat(long dG, long dD, const char* action) {
  Serial.print("Gauche: "); Serial.print(dG);
  Serial.print(" cm | Droit: "); Serial.print(dD);
  Serial.print(" cm | Action: "); Serial.println(action);
}
 
/* eviterObstacle(sens) — Rôle : à l'arrêt, tourne par petits pas en
 * re-mesurant, jusqu'à voie dégagée (hystérésis SEUIL_DEGAGE_CM).
 * Si un tour complet ne suffit pas : recul, la boucle retentera. */
void eviterObstacle(char sens) {
  reglerVitesse(VITESSE_ROTATION);
  for (int pas = 0; pas < MAX_PAS_ROTATION; pas++) {
    (sens == 'D') ? tournerDroite() : tournerGauche();
    delay(PAS_ROTATION_MS);
    arreter();
    delay(60);                             // Stabilisation avant mesure
    long dG = mesureCapteur(0), dD = mesureCapteur(1);
    if (!capteurOK[0]) dG = dD;            // Mode dégradé : le capteur
    if (!capteurOK[1]) dD = dG;            // valide couvre les deux côtés
    afficherEtat(dG, dD, "Rotation...");
    if (dG > SEUIL_DEGAGE_CM && dD > SEUIL_DEGAGE_CM) {
      reglerVitesse(VITESSE_AVANCE);
      return;                              // Voie dégagée : on repart
    }
  }
  afficherEtat(0, 0, "Bloque -> recul");
  reculer(); delay(DUREE_RECUL_MS); arreter();
  reglerVitesse(VITESSE_AVANCE);
}
 
/* loop() — Rôle : boucle principale. Libre -> avance ; obstacle lointain
 * -> arc progressif ; obstacle proche -> stop puis rotation ; gère le
 * cul-de-sac et le mode dégradé (1 seul capteur valide). */
void loop() {
  long dG = mesureCapteur(0), dD = mesureCapteur(1);
  if (!capteurOK[0] && !capteurOK[1]) {    // Les 2 capteurs HS : sécurité
    afficherEtat(dG, dD, "2 capteurs HS -> ARRET");
    arreter(); delay(500); return;
  }
  if (!capteurOK[0]) dG = dD;              // Mode dégradé : on recopie la
  if (!capteurOK[1]) dD = dG;              // mesure du capteur valide
  bool procheG = (dG < SEUIL_OBSTACLE_CM), procheD = (dD < SEUIL_OBSTACLE_CM);
 
  if (procheG || procheD) {                // --- Obstacle proche ---
    arreter(); delay(150);                 // Stop AVANT de décider
    char sens;
    if (procheG && procheD) {              // Cul-de-sac : recul + même sens
      afficherEtat(dG, dD, "CUL-DE-SAC -> recul");
      reculer(); delay(DUREE_RECUL_MS); arreter();
      sens = derniereDirection;
    } else if (procheG) {
      afficherEtat(dG, dD, "Obstacle GAUCHE -> stop, virage droite");
      sens = 'D';
    } else {
      afficherEtat(dG, dD, "Obstacle DROIT -> stop, virage gauche");
      sens = 'G';
    }
    derniereDirection = sens;
    eviterObstacle(sens);
  } else if (dG < SEUIL_ANTICIP_CM && dG <= dD) { // --- Anticipation ---
    afficherEtat(dG, dD, "Anticipation -> arc droite");
    derniereDirection = 'D'; arc('D');
  } else if (dD < SEUIL_ANTICIP_CM) {
    afficherEtat(dG, dD, "Anticipation -> arc gauche");
    derniereDirection = 'G'; arc('G');
  } else {                                 // --- Voie libre ---
    afficherEtat(dG, dD, "Avance");
    reglerVitesse(VITESSE_AVANCE);         // Reset après un éventuel arc
    avancer();
  }
  delay(60);
}
 