/*
  ============================================================================
  TELECOMMANDE M5STACK ATOMS3 + JOYSTICK UNIT (I2C) -> CUBE RUBIK'S LED
  Liaison ESP-NOW en broadcast (le cube n'a pas besoin d'etre connu).

  Materiel :
   - M5Stack AtomS3 : ecran LCD GC9107 128x128, bouton G41 (appui = LOW)
   - Bibliotheque M5GFX (inclus dans M5Unified) : brochage ecran gere
     automatiquement
   - Joystick Unit M5Stack (I2C, adresse 0x52) branche sur le port Grove
     (HY2.0-4P) de l'AtomS3 : le programme detecte automatiquement le
     cablage SDA/SCL (G1/G2), dans un sens ou dans l'autre.

  Utilisation :
   - stick HAUT/BAS (ou GAUCHE/DROITE) : deplacer le curseur
     (garder le stick incline = repetition automatique)
   - CLIC sur le stick : valider l'item affiche en inversé
   - APPUI LONG sur le stick (> 0,6 s) : RETOUR (remonter d'un niveau)
   - bouton G41 de l'AtomS3 : valider (en parallele, au cas ou)

  MENUS :
   Principal                          Sous-menus
   1. MODE      [SOLVER/MANUEL]       PAS-A-PAS > : MARCHE ('P') / AVANCER ('+')
   2. FINI                                   / RECULER ('-') / RETOUR
   3. MELANGE                         MORCEAU  > : les 7 titres + RETOUR
   4. AUTO      [OUI/NON]
   5. PAS-A-PAS >
   6. SON       [ON/OFF]
   7. MUSIQUE   [ALEA/FIXE]
   8. MORCEAU   [nom court]

  IMPORTANT : la liaison avec le cube est a sens unique (broadcast). La
  telecommande affiche l'etat QU'ELLE ENVOIE : si quelqu'un change aussi les
  reglages sur le cube (boutons BP1/BP2), l'affichage peut devenir faux.

  Commandes envoyees au cube (1 octet, sauf 'T' = 2 octets) :
    'M' bascule mode, 'R' position finie, 'S' melange, 'L' boucle auto,
    'P' pas-a-pas ON/OFF, '+' avancer, '-' reculer,
    'N' son ON/OFF, 'A' musique aleatoire ON/OFF, 'T'+index morceau final.
  ============================================================================
*/
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
// Ecran de l'AtomS3 : pilote GC9107 via la bibliotheque M5GFX (M5Stack).
// M5GFX detecte automatiquement la carte, le brochage et le retroeclairage.
#include <M5GFX.h>

#define BTN       41          // bouton de l'AtomS3 (appui = LOW)
#define JOY_ADDR  0x52        // adresse I2C du Joystick Unit M5Stack

M5GFX tft ;

uint8_t adresseBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF} ;

// ---------------------------------------------------------------------------
// ETAT AFFICHE PAR LA TELECOMMANDE (copie locale de ce qu'elle envoie)
// ---------------------------------------------------------------------------
bool    modeManuel       = false ;   // 'M' : bascule solver <-> manuel
bool    boucleAuto       = false ;   // 'L' : relance automatique apres 3 s
bool    pasAPasOn        = false ;   // 'P' : resolution coup par coup
bool    sonOn            = true ;    // 'N' : son ON/OFF
bool    musiqueAleatoire = true ;    // 'A' : musique de fin aleatoire
uint8_t morceauChoisi    = 0 ;       // 'T'+i : morceau final impose

// Titres des 7 morceaux (version complete pour le sous-menu)
const char *TITRES[7] = { "Big Ben", "Rule Britannia", "Ode a la joie",
                          "Toccata BWV 565", "Passacaille 582",
                          "Veilleur BWV 645", "Carmina Burana" } ;
// Versions courtes pour la ligne MORCEAU du menu principal (max ~11 cars)
const char *TITRES_COURTS[7] = { "Big Ben", "RuleBrit.", "Ode joie",
                                 "Toccata", "Passacaille", "Wachet auf",
                                 "Carmina" } ;

// ---------------------------------------------------------------------------
// STRUCTURE DES MENUS
// ---------------------------------------------------------------------------
#define ECRAN_PRINCIPAL  0
#define ECRAN_PAS        1
#define ECRAN_MORCEAU    2
uint8_t ecran = ECRAN_PRINCIPAL ;   // menu courant
uint8_t curseur = 0 ;               // item surligne dans le menu courant
#define N_PRINCIPAL 8
#define N_PAS       4
#define N_MORCEAU   8               // 7 titres + RETOUR
#define LIGNE_H     14              // hauteur d'une ligne (pixels)
#define Y_ITEMS     14              // premiere ligne sous le bandeau titre

// ---------------------------------------------------------------------------
// JOYSTICK
// ---------------------------------------------------------------------------
// Protocole officiel M5Stack (registres 0x52..0x54) : 3 octets X, Y, BTN.
// X et Y sont des valeurs 8 bits (centre vers 128) : on calibre le centre
// au demarrage. BTN : la polarite (0 ou 1 = appui) est auto-detectee ->
// NE PAS APPUYER sur le stick pendant la calibration du demarrage.
#define JOY_INVERSE   false    // passer a true si HAUT/BAS semble inverse
#define SEUIL_JOY     60       // inclinaison a partir de laquelle on bouge
#define SEUIL_RECEN   30       // retour au centre (hysteresis)
#define DELAI_REP     220      // repetition (ms) tant que le stick est incline
#define PREM_REP      350      // delai avant la 1ere repetition

bool     joyPresent = false ;   // joystick detecte sur l'I2C ?
int16_t  centreX = 128, centreY = 128 ; // centre calibre
uint8_t  btnInit = 0 ;          // valeur du bouton relevee au demarrage
bool     stickActif = false ;   // stick incline (attente du recentrage)
uint32_t tProchaineRep = 0 ;    // repetition en cours
bool     clicEnCours = false ;  // bouton (stick ou G41) maintenu
uint32_t tClic = 0 ;            // debut de l'appui en cours

// ---------------------------------------------------------------------------
// AFFICHAGE
// ---------------------------------------------------------------------------
// Construit la ligne "etat" d'un item du menu principal (a droite du nom)
void etatPrincipal(uint8_t i, char *dest, size_t taille)
{
  switch(i)
  {
    case 0 : snprintf(dest, taille, modeManuel ? "MANUEL" : "SOLVER") ; break ;
    case 1 : dest[0] = '\0' ;                                              break ;
    case 2 : dest[0] = '\0' ;                                              break ;
    case 3 : snprintf(dest, taille, boucleAuto ? "OUI" : "NON") ;      break ;
    case 4 : dest[0] = '\0' ;                                              break ;
    case 5 : snprintf(dest, taille, sonOn ? "ON" : "OFF") ;            break ;
    case 6 : snprintf(dest, taille, musiqueAleatoire ? "ALEA" : "FIXE") ; break ;
    case 7 : snprintf(dest, taille, TITRES_COURTS[morceauChoisi]) ;    break ;
  }
}

// Dessine le bandeau titre (fond bleu, texte blanc)
void dessineTitre(const char *titre)
{
  tft.fillRect(0, 0, 128, 12, 0x0018) ;            // bleu fonce
  tft.setTextColor(0xFFFF) ;                        // blanc
  tft.setTextSize(1) ;
  tft.setCursor(4, 3) ;
  tft.print(titre) ;
}

// Dessine un menu complet : 1 item par ligne, curseur en inversé
void dessineMenu(const char *titre, const char **noms, const char **etats, uint8_t n)
{
  tft.fillScreen(0x0000) ;
  dessineTitre(titre) ;
  char buf[22] ;
  for(uint8_t i = 0 ; i < n ; i++)
  {
    uint16_t y = Y_ITEMS + i * LIGNE_H ;
    if(i == curseur)
    {
      tft.fillRect(0, y, 128, LIGNE_H, 0xFFFF) ;   // curseur : fond blanc
      tft.setTextColor(0x0000) ;                    // texte noir
    }
    else
    {
      tft.setTextColor(0xFFFF) ;                    // texte blanc
    }
    tft.setCursor(4, y + 3) ;
    tft.print(noms[i]) ;
    if(etats && etats[i][0] != '\0')
    {
      snprintf(buf, sizeof(buf), "%s", etats[i]) ;
      tft.setCursor(128 - 4 - 6 * strlen(buf), y + 3) ;   // aligne a droite
      tft.print(buf) ;
    }
  }
}

// Rafraichit l'ecran selon le menu courant
void afficheEcran()
{
  if(ecran == ECRAN_PRINCIPAL)
  {
    static const char *noms[N_PRINCIPAL] =
      { "MODE", "FINI", "MELANGE", "AUTO", "PAS-A-PAS >", "SON",
        "MUSIQUE", "MORCEAU" } ;
    const char *etats[N_PRINCIPAL] ;
    static char bufs[N_PRINCIPAL][8] ;
    char et[8] ;
    for(uint8_t i = 0 ; i < N_PRINCIPAL ; i++)
    {
      etatPrincipal(i, et, sizeof(et)) ;
      snprintf(bufs[i], sizeof(bufs[i]), "%s", et) ;
      etats[i] = bufs[i] ;
    }
    dessineMenu("CUBE RUBIK", noms, etats, N_PRINCIPAL) ;
  }
  else if(ecran == ECRAN_PAS)
  {
    static const char *noms[N_PAS] = { "MARCHE (P)", "AVANCER (+)",
                                       "RECULER (-)", "RETOUR" } ;
    const char *etats[N_PAS] ;
    static char bufs[N_PAS][8] ;
    snprintf(bufs[0], 8, pasAPasOn ? "ON" : "OFF") ;
    bufs[1][0] = '\0' ; bufs[2][0] = '\0' ; bufs[3][0] = '\0' ;
    for(uint8_t i = 0 ; i < N_PAS ; i++) etats[i] = bufs[i] ;
    dessineMenu("PAS-A-PAS", noms, etats, N_PAS) ;
  }
  else
  {
    static const char *noms[N_MORCEAU] =
      { TITRES[0], TITRES[1], TITRES[2], TITRES[3], TITRES[4], TITRES[5],
        TITRES[6], "RETOUR" } ;
    const char *etats[N_MORCEAU] ;
    static char bufs[N_MORCEAU][8] ;
    for(uint8_t i = 0 ; i < N_MORCEAU ; i++) bufs[i][0] = '\0' ;
    if(morceauChoisi < 7) snprintf(bufs[morceauChoisi], 8, "CHOISI") ;
    for(uint8_t i = 0 ; i < N_MORCEAU ; i++) etats[i] = bufs[i] ;
    dessineMenu("MORCEAU FINAL", noms, etats, N_MORCEAU) ;
  }
}

// ---------------------------------------------------------------------------
// ENVOI ESP-NOW
// ---------------------------------------------------------------------------
void feedback(const char *msg)
{
  // ecran inverse complet le temps de l'envoi
  tft.fillScreen(0xFFFF) ;
  tft.setTextColor(0x0000) ;
  tft.setTextSize(1) ;
  tft.setCursor(20, 56) ;
  tft.print("ENVOI") ;
  tft.setCursor(10, 68) ;
  tft.print(msg) ;
  delay(250) ;
  afficheEcran() ;
}

void envoyer(const uint8_t *data, int len, const char *msg)
{
  esp_now_send(adresseBroadcast, data, len) ;
  Serial.printf("Envoi : %s\n", msg) ;
  feedback(msg) ;
}

void envoyer1(uint8_t c, const char *msg) { envoyer(&c, 1, msg) ; }

// ---------------------------------------------------------------------------
// ACTIONS
// ---------------------------------------------------------------------------
void valider()
{
  if(ecran == ECRAN_PRINCIPAL)
  {
    switch(curseur)
    {
      case 0 : envoyer1('M', "MODE") ;              modeManuel = !modeManuel ; break ;
      case 1 : envoyer1('R', "POSITION FINIE") ;    break ;
      case 2 : envoyer1('S', "MELANGE") ;           break ;
      case 3 : envoyer1('L', "BOUCLE AUTO") ;       boucleAuto = !boucleAuto ; break ;
      case 4 : ecran = ECRAN_PAS ;    curseur = 0 ; break ;
      case 5 : envoyer1('N', sonOn ? "SON OFF" : "SON ON") ;
               sonOn = !sonOn ;                     break ;
      case 6 : envoyer1('A', musiqueAleatoire ? "MUSIQUE FIXE" : "MUSIQUE ALEA") ;
               musiqueAleatoire = !musiqueAleatoire ; break ;
      case 7 : ecran = ECRAN_MORCEAU ; curseur = 0 ; break ;
    }
  }
  else if(ecran == ECRAN_PAS)
  {
    switch(curseur)
    {
      case 0 : envoyer1('P', pasAPasOn ? "PAS-A-PAS OFF" : "PAS-A-PAS ON") ;
               pasAPasOn = !pasAPasOn ;             break ;
      case 1 : envoyer1('+', "AVANCER 1 COUP") ;    break ;
      case 2 : envoyer1('-', "RECULER 1 COUP") ;    break ;
      case 3 : ecran = ECRAN_PRINCIPAL ; curseur = 4 ; break ;
    }
  }
  else                                              // ECRAN_MORCEAU
  {
    if(curseur < 7)
    {
      uint8_t buf[2] = { 'T', curseur } ;
      char msg[26] ;
      snprintf(msg, sizeof(msg), "MORCEAU : %s", TITRES[curseur]) ;
      envoyer(buf, 2, msg) ;
      morceauChoisi = curseur ;
      musiqueAleatoire = false ;
    }
    else
    {
      ecran = ECRAN_PRINCIPAL ; curseur = 7 ;
    }
  }
  afficheEcran() ;
}

// Item suivant (appui court)
void suivant()
{
  uint8_t n = (ecran == ECRAN_PRINCIPAL) ? N_PRINCIPAL :
              (ecran == ECRAN_PAS)       ? N_PAS : N_MORCEAU ;
  curseur = (curseur + 1) % n ;
  afficheEcran() ;
}

// Item precedent (stick vers le haut / la gauche)
void precedent()
{
  uint8_t n = (ecran == ECRAN_PRINCIPAL) ? N_PRINCIPAL :
              (ecran == ECRAN_PAS)       ? N_PAS : N_MORCEAU ;
  curseur = (curseur + n - 1) % n ;
  afficheEcran() ;
}

// Remonter d'un niveau (appui long sur le stick)
void retour()
{
  if(ecran == ECRAN_PAS)          { ecran = ECRAN_PRINCIPAL ; curseur = 4 ; }
  else if(ecran == ECRAN_MORCEAU) { ecran = ECRAN_PRINCIPAL ; curseur = 7 ; }
  afficheEcran() ;
}

// ---------------------------------------------------------------------------
// JOYSTICK : LECTURE ET TRAITEMENT
// ---------------------------------------------------------------------------
// Lecture brute : 3 octets X, Y, BTN (protocole M5Stack, registre 0x52)
void litJoystickBrute(uint8_t *x, uint8_t *y, uint8_t *b)
{
  *x = (uint8_t)centreX ; *y = (uint8_t)centreY ; *b = btnInit ;
  if(!joyPresent) return ;
  Wire.requestFrom((uint8_t)JOY_ADDR, (uint8_t)3) ;
  if(Wire.available() >= 3)
  {
    *x = Wire.read() ; *y = Wire.read() ; *b = Wire.read() ;
  }
}

// Detecte sur quelle paire SDA/SCL le joystick est cablé (G1/G2 ou G2/G1)
void initJoystick()
{
  const int essais[2][2] = { {1, 2}, {2, 1} } ;      // {SDA, SCL}
  int trouve = -1 ;                                  // essai qui a repondu
  for(int e = 0 ; e < 2 && trouve < 0 ; e++)
  {
    Wire.end() ;
    Wire.begin(essais[e][0], essais[e][1]) ;
    Wire.beginTransmission(JOY_ADDR) ;
    if(Wire.endTransmission() == 0) trouve = e ;     // ACK recu : trouve !
  }
  joyPresent = (trouve >= 0) ;
  if(joyPresent)
    Serial.printf("Joystick detecte (SDA=G%d, SCL=G%d)\n",
                  essais[trouve][0], essais[trouve][1]) ;
  else
    Serial.println("Joystick ABSENT : bouton G41 seul") ;
}

// Calibration au demarrage : centre des axes + polarite du bouton
void calibreJoystick()
{
  tft.fillScreen(0x0000) ;
  tft.setTextColor(0xFFFF) ;
  tft.setTextSize(1) ;
  tft.setCursor(4, 52) ; tft.print("CALIBRATION") ;
  tft.setCursor(4, 64) ;
  tft.print(joyPresent ? "ne pas toucher..." : "JOYSTICK ABSENT") ;
  if(!joyPresent) { delay(800) ; return ; }

  long sx = 0, sy = 0 ;
  const int N = 20 ;
  for(int i = 0 ; i < N ; i++)
  {
    uint8_t x, y, b ;
    litJoystickBrute(&x, &y, &b) ;
    sx += x ; sy += y ;
    if(i == 0) btnInit = b ;          // polarite du bouton relevee a vide
    delay(20) ;
  }
  centreX = (int16_t)(sx / N) ;
  centreY = (int16_t)(sy / N) ;
  Serial.printf("Joystick calibre : centre X=%d Y=%d, BTN repos=%d\n",
                centreX, centreY, btnInit) ;
}

// Traite un appui (stick ou G41) : court = valider, long = retour
void gereClic(bool presse)
{
  if(presse && !clicEnCours)
  {
    clicEnCours = true ;
    tClic = millis() ;
  }
  if(!presse && clicEnCours)
  {
    clicEnCours = false ;
    if(millis() - tClic > 600) retour() ;       // appui long : remonter
    else                       valider() ;      // appui court : valider
  }
}

// Traite les mouvements du stick (avec repetition tant qu'il reste incline)
void gereStick()
{
  if(!joyPresent) return ;
  uint8_t bx, by, bb ;
  litJoystickBrute(&bx, &by, &bb) ;
  int dx = (int)bx - centreX ;
  int dy = (int)by - centreY ;
#if JOY_INVERSE
  dy = -dy ;
#endif
  gereClic(bb != btnInit) ;                     // clic sur le stick

  int mvt = 0 ;                                 // -1 = precedent, +1 = suivant
  if(dy > SEUIL_JOY || dx > SEUIL_JOY)       mvt = +1 ;
  else if(dy < -SEUIL_JOY || dx < -SEUIL_JOY) mvt = -1 ;

  int adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy ;
  if(adx < SEUIL_RECEN && ady < SEUIL_RECEN) stickActif = false ;

  if(mvt != 0 && !stickActif)
  {
    if(mvt > 0) suivant() ; else precedent() ;
    stickActif = true ;
    tProchaineRep = millis() + PREM_REP ;
  }
  else if(mvt != 0 && stickActif && (int32_t)(millis() - tProchaineRep) >= 0)
  {
    if(mvt > 0) suivant() ; else precedent() ;
    tProchaineRep = millis() + DELAI_REP ;
  }
}

// ---------------------------------------------------------------------------
// SETUP / LOOP
// ---------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200) ;

  tft.init() ;                                      // init ecran (M5GFX)
  tft.setRotation(2) ;                              // bouton G41 en bas (0..3 si texte tourne)

  initJoystick() ;
  calibreJoystick() ;                               // ecran "CALIBRATION" ~0,5 s
  afficheEcran() ;

  pinMode(BTN, INPUT_PULLUP) ;                      // bouton G41 (appui = LOW)

  WiFi.mode(WIFI_STA) ;
  WiFi.disconnect() ;
  if(esp_now_init() != ESP_OK)
  {
    Serial.println("ESP-NOW : echec d'initialisation") ;
    tft.fillScreen(0x6000) ;
    tft.setTextColor(0x0000) ;
    tft.setCursor(8, 56) ;
    tft.print("ESP-NOW : ECHEC") ;
    return ;
  }
  esp_now_peer_info_t peer = {} ;
  memcpy(peer.peer_addr, adresseBroadcast, 6) ;
  peer.channel = 0 ;                                // canal courant
  peer.ifidx   = WIFI_IF_STA ;
  peer.encrypt = false ;
  esp_now_add_peer(&peer) ;

  Serial.printf("Telecommande AtomS3 + joystick prete. MAC : %s\n",
                WiFi.macAddress().c_str()) ;
}

void loop()
{
  gereClic(digitalRead(BTN) == LOW) ;               // bouton G41 en parallele
  gereStick() ;                                     // stick : curseur + clic
  delay(10) ;
}
