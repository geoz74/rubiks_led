/*
  ============================================================================
  TELECOMMANDE M5STACK ATOM MATRIX -> CUBE RUBIK'S LED  (liaison ESP-NOW)
  ============================================================================
  L'Atom envoie un octet en broadcast ESP-NOW au cube :
    'M' = basculer mode solver <-> mode manuel
    'R' = remettre le cube en position finie
    'S' = nouveau melange + nouvelle resolution
    'L' = boucle auto ON/OFF (nouvelle resolution 3 s apres la fin, a l'infini)
    'P' = mode pas-a-pas ON/OFF
    '+' = pas-a-pas : avancer d'un coup
    '-' = pas-a-pas : reculer d'un coup

  Utilisation (un seul bouton) :
    - appui COURT  : menu suivant (l'icone change sur la matrice 5x5)
    - appui LONG (> 0,8 s) : envoi de la commande affichee (flash blanche)

  Menu (7 items) :
    1. MODE    (bleu, plein)               : basculer solver <-> manuel
    2. FINI    (vert, plein)               : remise en position finie
    3. MELANGE (jaune, damier)             : nouveau melange + resolution
    4. AUTO    (cyan, damier inverse)      : boucle auto ON/OFF
    5. PAS     (magenta, colonnes paires)  : pas-a-pas ON/OFF
    6. AVANCE  (rouge, chevrons >>)        : avancer d'un coup (en pas-a-pas)
    7. RECULE  (orange, chevrons <<)       : reculer d'un coup (en pas-a-pas)

  Aucune configuration d'adresse : l'envoi se fait en broadcast
  FF:FF:FF:FF:FF:FF, le cube recoit quel que soit son MAC.
  ============================================================================
*/
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <esp_now.h>

#define BTN        39        // bouton de l'Atom Matrix (appui = LOW)
#define LED_PATTE  27        // matrice 5x5 interne

Adafruit_NeoPixel mat(25, LED_PATTE, NEO_GRB + NEO_KHZ800) ;

uint8_t adresseBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF} ;

const char    *NOMS[7]      = {"MODE", "FINI", "MELANGE", "AUTO", "PAS", "AVANCE", "RECULE"} ;
const uint8_t  CMDS[7]      = {'M', 'R', 'S', 'L', 'P', '+', '-'} ;
// couleurs au format 0xRRGGBB
const uint32_t COULEURS[7]  = {0x000060,   // bleu
                               0x006000,   // vert
                               0x606000,   // jaune
                               0x006060,   // cyan
                               0x600060,   // magenta
                               0x600000,   // rouge
                               0x603000} ; // orange

// pixels des double-chevrons (index i = ligne*5 + colonne)
const uint8_t CHEV_D[10] = {0, 6, 12, 16, 20,     2, 8, 14, 18, 22} ;   // ">>"
const uint8_t CHEV_G[10] = {4, 8, 12, 18, 24,     2, 6, 10, 16, 22} ;   // "<<"

uint8_t item = 0 ;

void afficheItem()
{
  mat.clear() ;
  switch(item)
  {
    case 2 :                                    // MELANGE : damier
      for(int i=0; i<25; i++)
        if((i/5 + i%5) % 2 == 0) mat.setPixelColor(i, COULEURS[2]) ;
      break ;
    case 3 :                                    // AUTO : damier inverse
      for(int i=0; i<25; i++)
        if((i/5 + i%5) % 2 == 1) mat.setPixelColor(i, COULEURS[3]) ;
      break ;
    case 4 :                                    // PAS : colonnes paires
      for(int i=0; i<25; i++)
        if((i%5) % 2 == 0) mat.setPixelColor(i, COULEURS[4]) ;
      break ;
    case 5 :                                    // AVANCE : double chevron droit
      for(int i=0; i<10; i++) mat.setPixelColor(CHEV_D[i], COULEURS[5]) ;
      break ;
    case 6 :                                    // RECULE : double chevron gauche
      for(int i=0; i<10; i++) mat.setPixelColor(CHEV_G[i], COULEURS[6]) ;
      break ;
    default :                                   // MODE / FINI : plein
      for(int i=0; i<25; i++) mat.setPixelColor(i, COULEURS[item]) ;
      break ;
  }
  mat.show() ;
}

void envoyer()
{
  Serial.printf("Envoi : %s\n", NOMS[item]) ;
  esp_now_send(adresseBroadcast, &CMDS[item], 1) ;
  for(int i=0; i<25; i++) mat.setPixelColor(i, 0x606060) ;  // flash blanche
  mat.show() ;
  delay(150) ;
  afficheItem() ;
}

void setup()
{
  Serial.begin(115200) ;
  pinMode(BTN, INPUT) ;            // pull-up externe sur la carte Atom
  mat.begin() ;
  mat.setBrightness(40) ;
  afficheItem() ;

  WiFi.mode(WIFI_STA) ;
  WiFi.disconnect() ;
  if(esp_now_init() != ESP_OK)
  {
    Serial.println("ESP-NOW : echec d'initialisation") ;
  }
  esp_now_peer_info_t peer = {} ;
  memcpy(peer.peer_addr, adresseBroadcast, 6) ;
  peer.channel = 0 ;               // canal courant
  peer.ifidx   = WIFI_IF_STA ;
  peer.encrypt = false ;
  esp_now_add_peer(&peer) ;

  Serial.printf("Telecommande prete (7 commandes). MAC de l'Atom : %s\n", WiFi.macAddress().c_str()) ;
}

void loop()
{
  if(digitalRead(BTN) == LOW)
  {
    uint32_t t0 = millis() ;
    while(digitalRead(BTN) == LOW) delay(10) ;    // attendre le relâchement
    if(millis() - t0 > 800) envoyer() ;           // appui long  : envoyer
    else { item = (item + 1) % 7 ; afficheItem() ; }  // appui court : menu
    delay(50) ;
  }
  delay(10) ;
}
