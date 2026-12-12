/*
  ============================================================================
  TELECOMMANDE M5STACK ATOMS3 (ECRAN LCD 128x128) -> CUBE RUBIK'S LED
  Liaison ESP-NOW en broadcast (le cube n'a pas besoin d'etre connu).

  Materiel :
   - M5Stack AtomS3 : ecran LCD ST7789 128x128, bouton G41 (appui = LOW)
   - Broches ecran : CS=5, DC=40, MOSI=38, SCLK=39, RST=42, retroeclairage BL=46

  Utilisation (un seul bouton) :
   - appui COURT  (< 0,5 s) : descendre le curseur (item suivant)
   - appui LONG  (> 0,5 s)  : valider l'item affiche en inversé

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

  Le curseur est affiche en surbrillance inversée (fond blanc, texte noir).
  L'etat de chaque choix est affiche a droite de l'item.

  IMPORTANT : la liaison est a sens unique (broadcast). La telecommande
  affiche l'etat QU'ELLE ENVOIE : si quelqu'un change aussi les reglages
  sur le cube (boutons BP1/BP2), l'affichage peut devenir faux.

  Commandes envoyees au cube (1 octet, sauf 'T' = 2 octets) :
    'M' bascule mode, 'R' position finie, 'S' melange, 'L' boucle auto,
    'P' pas-a-pas ON/OFF, '+' avancer, '-' reculer,
    'N' son ON/OFF, 'A' musique aleatoire ON/OFF, 'T'+index morceau final.
  ============================================================================
*/
#include <SPI.h>
// WiFi/esp_now AVANT les bibliotheques Adafruit : les tres vieilles versions
// d'Adafruit GFX (< 1.1.0) definissent une macro "swap(a,b)" qui casse les
// en-tetes C++ standard (<memory> -> unique_ptr.h) inclus par WiFi.h.
#include <WiFi.h>
#include <esp_now.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#ifdef swap
#undef swap                  // neutralise la macro des vieilles versions
#endif

#define BTN       41          // bouton de l'AtomS3 (appui = LOW)

// Ecran LCD ST7789 128x128 (liaison SPI logicielle, broches AtomS3)
#define PIN_CS    5
#define PIN_DC    40
#define PIN_MOSI  38
#define PIN_SCLK  39
#define PIN_RST   42
#define PIN_BL    46           // retroeclairage

Adafruit_ST7789 tft = Adafruit_ST7789(PIN_CS, PIN_DC, PIN_MOSI, PIN_SCLK, PIN_RST) ;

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
    bool sel = (i == curseur) ;
    if(sel)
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
      snprintf(bufs[i], sizeof(bufs[i]), "%s", et) ;   // copie de l'etat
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
    bufs[1][0] = '\0' ;
    bufs[2][0] = '\0' ;
    bufs[3][0] = '\0' ;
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

void envoyer1(uint8_t c, const char *msg)
{
  envoyer(&c, 1, msg) ;
}

// ---------------------------------------------------------------------------
// ACTIONS DE VALIDATION (appui long)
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

// ---------------------------------------------------------------------------
// SETUP / LOOP
// ---------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200) ;

  pinMode(PIN_BL, OUTPUT) ;
  digitalWrite(PIN_BL, HIGH) ;                      // retroeclairage allume
  tft.init(128, 128) ;
  tft.setRotation(2) ;                              // bouton G41 en bas
  afficheEcran() ;

  pinMode(BTN, INPUT_PULLUP) ;                      // appui = LOW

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

  Serial.printf("Telecommande AtomS3 prete. MAC : %s\n", WiFi.macAddress().c_str()) ;
}

void loop()
{
  if(digitalRead(BTN) == LOW)
  {
    uint32_t t0 = millis() ;
    while(digitalRead(BTN) == LOW) delay(10) ;      // attendre le relachement
    if(millis() - t0 > 500) valider() ;             // appui long : valider
    else                    suivant() ;             // appui court : curseur
    delay(80) ;                                     // anti-rebond
  }
  delay(10) ;
}
