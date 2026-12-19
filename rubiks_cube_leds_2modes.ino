/*
  ============================================================================
  RUBIK'S CUBE LED NEOPIXEL - ESP32-S2 - DEUX MODES DE FONCTIONNEMENT
  ============================================================================
  Matériel :
   - 6 faces de 10 LEDs NeoPixel (anneau de 8 + 2 LEDs centrales)
   - 2 capteurs magnétiques par face (détection du sens de rotation)
   - Bouton BP1 (broche B_BP1  = 37) : bascule en MODE MANUEL
   - Bouton BP2 (broche B_BP2  = 39) : bascule en MODE SOLVER
   - Buzzer sur la broche B_BUZ = 15 : "clack" à chaque rotation de face

  MODE SOLVER (par défaut au démarrage) :
   - Le cube affiché est remis en état résolu, puis mélangé sous vos yeux
     (25 mouvements visibles, un clack par quart de tour).
   - Le solveur "couche par couche" (méthode débutant en 7 étapes) calcule
     la solution, affiche chaque étape sur le moniteur série (115200 bauds)
     puis rejoue la solution sur les LEDs, un clack par quart de tour.
   - BP1 pendant l'animation : passage immédiat en mode manuel.
   - BP2 une fois résolu : nouveau mélange + nouvelle résolution.

  MODE MANUEL (BP1) :
   - Votre code d'origine : detec_rot() attend une rotation physique d'une
     face (capteurs CM1/CM2), applique rot() aux LEDs et sonne le clack.
   - La lecture des boutons BP2 est intégrée dans la boucle d'attente de
     detec_rot() : BP2 repasse en mode solver (qui repart d'un cube résolu
     et le remélange, car l'état réel des couleurs n'est pas mesurable).

  TELECOMMANDE ESP-NOW (M5Stack Atom Matrix), 7 commandes (1 octet) :
   - 'M' : basculer mode solver <-> manuel
   - 'R' : remettre le cube en position finie
   - 'S' : nouveau mélange + nouvelle résolution
   - 'L' : boucle auto ON/OFF (nouvelle résolution 3 s après la fin, à l'infini)
   - 'P' : mode pas-à-pas ON/OFF (la solution se joue coup par coup)
   - '+' : pas-à-pas : avancer d'un coup
   - '-' : pas-à-pas : reculer d'un coup
   À la fin de chaque résolution : une musique parmi 7, choisie au hasard.

  Correspondance des faces (choisie une fois pour toutes) :
   - Cube LED  : 0=dessus 1=devant 2=dessous 3=derrière 4=gauche 5=droite
   - Solveur   : 0=U(haut) 1=R(droite) 2=F(avant) 3=D(bas) 4=L(gauche) 5=B(arrière)
   - FACE_SOLVER_VERS_CUBE[U,R,F,D,L,B] = {dessus, droite, devant, dessous, gauche, derrière}
   - Sens : rot(face, 1) = quart de tour HORAIRE (vu de l'extérieur) = mouvement
     "U/R/F/D/L/B" du solveur ; rot(face, 2) = anti-horaire = mouvement noté '.
     (vérifié sur PC contre les tables PERM du solveur : la permutation des
     bandes latérales de la table RF correspond exactement au sens horaire
     pour les 6 faces)

  Le son "clack" : salve carrée ~715 Hz pendant ~8 ms sur B_BUZ (piézo passif).
  Ajustez CLACK_CYCLES / CLACK_DEMI_US selon le rendu souhaité.
  ============================================================================
*/

#ifndef ARDUINO
// ---------------------------------------------------------------------------
// Shim PC : permet de compiler et tester le sketch sur ordinateur
// (g++ -x c++ rubiks_cube_leds_2modes.ino)
// ---------------------------------------------------------------------------
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <cstdint>
#include <chrono>
struct SerialMock {
  void begin(unsigned long) {}
  void printf(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap);
  }
  void println(int v) { printf("%d\n", v); }
  void println(const char *s) { puts(s); }
};
static SerialMock Serial;
static unsigned long millis_pc() {
  using namespace std::chrono;
  return (unsigned long)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
#define millis millis_pc
static void delay_pc(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {}
}
#define delay delay_pc
static void delayMicroseconds_pc(unsigned long) {}
#define delayMicroseconds delayMicroseconds_pc
static void pinMode(int, int) {}
static int digitalRead(int) { return 1; }
static void digitalWrite(int, int) {}
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define HIGH 1
#define LOW 0
#else
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#endif


//-----------------------------------------------
#define DEBUG
//-----------------------------------------------
// def broches led
#define B_LEDF1 16
#define B_LEDF2 36
#define B_LEDF3 4
#define B_LEDF4 11
#define B_LEDF5 17
#define B_LEDF6 10
//-----------------------------------------------
// def broches capteurs position
#define CM1_F1  33
#define CM2_F1  18
#define CM1_F2  38
#define CM2_F2  40
#define CM1_F3  2
#define CM2_F3  3 //1 normalement mais semble cramée
#define CM1_F4  9
#define CM2_F4  7
#define CM1_F5 21
#define CM2_F5 34
#define CM1_F6 6
#define CM2_F6 8

//-------------------------------------------
//boutons reglages
#define B_BP1 37
#define B_BP2 39

#define B_BUZ 15
#define B_LDR

// faces
#define NB_CASE 10
#define NB_LED 8
#define NB_FACE 6
#define NB_COTE 4
#define NB_LC    3
#define NB_RVB 3
#define NB_COUL 8

//couleurs
#define VERT  0x600000
#define ROUGE  0x006000
#define BLEU  0x000060
#define ORANGE  0x1F6000
#define JAUNE  0x606000
#define VIOLET  0x006060
#define NOIR    0x000000
#define BLANC   0x606060
#define LUM     70
//------------------------------------------
// seuil de detection pour version magnet
#define SH_H 5000
#define SH_B 40
#define SA_H 20
#define SA_B 0

//------------------------------------------------------------------
//------------------------------------------------------------------

const uint8_t B1_FACE[NB_FACE] ={CM1_F1, CM1_F2, CM1_F3, CM1_F4, CM1_F5, CM1_F6} ;
const uint8_t B2_FACE[NB_FACE] ={CM2_F1, CM2_F2, CM2_F3, CM2_F4, CM2_F5, CM2_F6} ;
/* regle de rotation faces AH
 1-> 2-1 6-1 4-3 5-3
 2-> 1-3 5-2 3-1 6-2
 3-> 2-3 5-1 4-1 6-3
 4-> 1-1 6-4 3-3 5-4
 6-> 1-4 2-4 3-4 4-4
 5-> 1-2 4-2 3-2 2-2 */
const uint8_t RF[NB_FACE][NB_COTE][2]={{{4,2},{3,2},{5,0},{1,0}},
                                       {{0,0},{5,3},{2,2},{4,3}},
                                       {{5,2},{3,0},{4,0},{1,2}},
                                       {{0,2},{4,1},{2,0},{5,1}},
                                       {{0,1},{1,3},{2,1},{3,3}},
                                       {{0,3},{3,1},{2,3},{1,1}}} ;

const uint8_t DEC_COTE[NB_FACE] = {0, 1, 0, 0, 1, 3} ;
const uint8_t COTE[NB_COTE][NB_LC] = {{0,1,2},{2,3,4},{4,5,6},{6,7,0}} ;
const uint32_t COULEUR[NB_COUL] = {ROUGE,VIOLET,JAUNE,ORANGE,BLEU,VERT,NOIR,BLANC} ;

#ifdef ARDUINO
Adafruit_NeoPixel* FACES_PIX[] = { new Adafruit_NeoPixel (NB_CASE, B_LEDF1, NEO_RGB + NEO_KHZ800) ,
                                   new Adafruit_NeoPixel (NB_CASE, B_LEDF2, NEO_RGB + NEO_KHZ800) ,
                                   new Adafruit_NeoPixel (NB_CASE, B_LEDF3, NEO_RGB + NEO_KHZ800) ,
                                   new Adafruit_NeoPixel (NB_CASE, B_LEDF4, NEO_RGB + NEO_KHZ800) ,
                                   new Adafruit_NeoPixel (NB_CASE, B_LEDF5, NEO_RGB + NEO_KHZ800) ,
                                   new Adafruit_NeoPixel (NB_CASE, B_LEDF6, NEO_RGB + NEO_KHZ800) ,
                                  };
#endif

uint32_t CUBE[NB_FACE][NB_CASE] ;
uint32_t CUBEP [NB_FACE][NB_CASE];

// ===========================================================================
// SOLVEUR "COUCHE PAR COUCHE" (modèle interne 54 autocollants)
// ===========================================================================
enum { U = 0, R = 1, F = 2, D = 3, L = 4, B = 5 };

// PERM[f][dst] = src  : après un quart de tour horaire de la face f,
// le nouvel autocollant dst reçoit l'ancien autocollant src.
static const uint8_t PERM[6][54] = {
  {6,3,0,7,4,1,8,5,2,45,46,47,12,13,14,15,16,17,9,10,11,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,18,19,20,39,40,41,42,43,44,36,37,38,48,49,50,51,52,53},
  {0,1,20,3,4,23,6,7,26,15,12,9,16,13,10,17,14,11,18,19,29,21,22,32,24,25,35,27,28,51,30,31,48,33,34,45,36,37,38,39,40,41,42,43,44,8,46,47,5,49,50,2,52,53},
  {0,1,2,3,4,5,44,41,38,6,10,11,7,13,14,8,16,17,24,21,18,25,22,19,26,23,20,15,12,9,30,31,32,33,34,35,36,37,27,39,40,28,42,43,29,45,46,47,48,49,50,51,52,53},
  {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,24,25,26,18,19,20,21,22,23,42,43,44,33,30,27,34,31,28,35,32,29,36,37,38,39,40,41,51,52,53,45,46,47,48,49,50,15,16,17},
  {53,1,2,50,4,5,47,7,8,9,10,11,12,13,14,15,16,17,0,19,20,3,22,23,6,25,26,18,28,29,21,31,32,24,34,35,42,39,36,43,40,37,44,41,38,45,46,33,48,49,30,51,52,27},
  {11,14,17,3,4,5,6,7,8,9,10,35,12,13,34,15,16,33,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,36,39,42,2,37,38,1,40,41,0,43,44,51,48,45,52,49,46,53,50,47}
};

static uint8_t cube[54];

// Historique des coups (encodage face*4 + nbQuartsDeTour)
static const int HIST_MAX = 400;
static uint8_t hist[HIST_MAX];
int histLen = 0;

static const char LETTRE[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
// Affichage couleurs : U=Jaune, R=Rouge, F=Vert, D=Blanc, L=Orange, B=Bleu
static const char CAR_COUL[6] = {'Y', 'R', 'G', 'W', 'O', 'B'};

void moveFace(int face, int q) {   // q = 1 (horaire), 2 (demi-tour), 3 (anti-horaire)
  if (histLen < HIST_MAX) hist[histLen++] = (uint8_t)(face * 4 + q);
  for (int t = 0; t < q; t++) {
    uint8_t tmp[54];
    for (int i = 0; i < 54; i++) tmp[i] = cube[PERM[face][i]];
    memcpy(cube, tmp, sizeof(cube));
  }
}

void resetCube() {
  for (int f = 0; f < 6; f++)
    for (int i = 0; i < 9; i++) cube[f * 9 + i] = f;
  histLen = 0;
}

bool cubeResolu() {
  for (int f = 0; f < 6; f++)
    for (int i = 0; i < 9; i++)
      if (cube[f * 9 + i] != f) return false;
  return true;
}

// ---------------------------------------------------------------------------
// Recherche de pièces
// ---------------------------------------------------------------------------
static const uint8_t ARETE[12][2] = {   // paires d'autocollants des 12 arêtes
  {7,19},{5,10},{1,46},{3,37},          // UF UR UB UL
  {28,25},{32,16},{34,52},{30,43},      // DF DR DB DL
  {23,12},{21,41},{48,14},{50,39}       // FR FL BR BL
};
static const uint8_t COIN[8][3] = {     // triplets d'autocollants des 8 coins
  {8,20,9},{2,11,45},{0,47,36},{6,38,18},     // UFR URB UBL ULF
  {29,26,15},{35,17,51},{33,53,42},{27,44,24} // DFR DRB DBL DLF
};

// Trouve l'arête portant les couleurs c1,c2 ; s1 porte c1, s2 porte c2.
bool findEdge(int c1, int c2, int &s1, int &s2) {
  for (int e = 0; e < 12; e++) {
    int a = cube[ARETE[e][0]], b = cube[ARETE[e][1]];
    if (a == c1 && b == c2) { s1 = ARETE[e][0]; s2 = ARETE[e][1]; return true; }
    if (a == c2 && b == c1) { s1 = ARETE[e][1]; s2 = ARETE[e][0]; return true; }
  }
  return false;
}

// Trouve le coin portant c1,c2,c3 ; s1 porte c1, etc.
bool findCorner(int c1, int c2, int c3, int &s1, int &s2, int &s3) {
  for (int c = 0; c < 8; c++) {
    int v[3] = { cube[COIN[c][0]], cube[COIN[c][1]], cube[COIN[c][2]] };
    for (int p = 0; p < 3; p++) {
      if (v[p] != c1) continue;
      for (int q = 0; q < 3; q++) {
        if (q == p || v[q] != c2) continue;
        int r = 3 - p - q;
        if (v[r] == c3) {
          s1 = COIN[c][p]; s2 = COIN[c][q]; s3 = COIN[c][r]; return true;
        }
      }
    }
  }
  return false;
}

// Voisins latéraux (autour de l'axe haut/bas) : F->R->B->L->F
int voisinDroit(int f)  { return (f == F) ? R : (f == R) ? B : (f == B) ? L : F; }
int voisinGauche(int f) { return (f == F) ? L : (f == L) ? B : (f == B) ? R : F; }

// ---------------------------------------------------------------------------
// ÉTAPE 1 : croix blanche (face du bas)
// ---------------------------------------------------------------------------
// Autocollants du bas (D) et latéral adjacent, indexés par face F,R,B,L
static const uint8_t DSL[6] = {0, 32, 28, 0, 30, 34};   // D5, D1, D3, D7
static const uint8_t SSL[6] = {0, 16, 25, 0, 43, 52};   // R7, F7, L7, B7

bool croixBlancheOK(int f) { return cube[DSL[f]] == D && cube[SSL[f]] == f; }

// Face dont le quart de tour horaire sort l'arête du slot (a,b) vers le haut
int faceExtraction(int a, int b) {
  if ((a == F && b == R) || (a == R && b == F)) return R;
  if ((a == F && b == L) || (a == L && b == F)) return F;
  if ((a == B && b == R) || (a == R && b == B)) return B;
  return L;
}

void croixBlanche() {
  const int ordre[4] = {F, R, B, L};
  for (int i = 0; i < 4; i++) {
    int f = ordre[i];
    for (int garde = 0; garde < 16 && !croixBlancheOK(f); garde++) {
      int sw, so;
      findEdge(D, f, sw, so);
      int fw = sw / 9, fo = so / 9;
      if (fw == U || fo == U) {
        // Arête dans la couche du haut : la placer au-dessus de sa face
        while (true) {
          findEdge(D, f, sw, so);
          int cote = (sw / 9 == U) ? so / 9 : sw / 9;
          if (cote == f) break;
          moveFace(U, 1);
        }
        findEdge(D, f, sw, so);
        if (sw / 9 == U) moveFace(f, 2);  // blanc vers le haut -> demi-tour
        else moveFace(f, 1);              // mal orientée -> vers le milieu
      } else if (fw == D || fo == D) {
        // Dans la couche du bas, mauvais slot ou retournée
        moveFace((fw == D) ? fo : fw, 1);
      } else {
        // Dans la tranche du milieu : extraire vers le haut (croix préservée)
        int x = faceExtraction(fw, fo);
        moveFace(x, 1); moveFace(U, 1); moveFace(x, 3);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 2 : coins blancs
// ---------------------------------------------------------------------------
static const int CA[4] = {F, R, B, L};   // slots DFR DRB DBL DLF : faces (a,b)
static const int CB[4] = {R, B, L, F};
static const uint8_t CDS[4][3] = {{29,26,15},{35,17,51},{33,53,42},{27,44,24}};

bool coinBlancOK(int s) {
  return cube[CDS[s][0]] == D && cube[CDS[s][1]] == CA[s] && cube[CDS[s][2]] == CB[s];
}

void coinsBlancs() {
  for (int s = 0; s < 4; s++) {
    int a = CA[s], b = CB[s];
    for (int garde = 0; garde < 16 && !coinBlancOK(s); garde++) {
      int s1, s2, s3;
      findCorner(D, a, b, s1, s2, s3);
      int f1 = s1 / 9, f2 = s2 / 9, f3 = s3 / 9;
      if (f1 == U || f2 == U || f3 == U) {
        // Tourner U jusqu'à ce que le coin soit au-dessus de son slot
        while (true) {
          findCorner(D, a, b, s1, s2, s3);
          int fa = s1 / 9, fb = s2 / 9, fc = s3 / 9;
          bool surF = (fa == a || fb == a || fc == a);
          bool surB = (fa == b || fb == b || fc == b);
          if (surF && surB) break;
          moveFace(U, 1);
        }
        findCorner(D, a, b, s1, s2, s3);
        int wf = s1 / 9;   // face sur laquelle repose le blanc
        if (wf == a)      { moveFace(a, 3); moveFace(U, 3); moveFace(a, 1); }
        else if (wf == b) { moveFace(b, 1); moveFace(U, 1); moveFace(b, 3); }
        else { moveFace(b, 1); moveFace(U, 2); moveFace(b, 3);
               moveFace(U, 3); moveFace(b, 1); moveFace(U, 1); moveFace(b, 3); }
      } else {
        // Coin dans la couche du bas, mal placé : on l'extrait vers le haut
        int nd[2], nn = 0;
        if (f1 != D) nd[nn++] = f1;
        if (f2 != D) nd[nn++] = f2;
        if (f3 != D) nd[nn++] = f3;
        int x = (voisinDroit(nd[0]) == nd[1]) ? nd[1] : nd[0];
        moveFace(x, 1); moveFace(U, 1); moveFace(x, 3);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 3 : arêtes de la tranche du milieu
// ---------------------------------------------------------------------------
static const uint8_t MSL[6][2] = {{0,0},{14,48},{23,12},{0,0},{41,21},{50,39}};
// slot (f, voisinDroit(f)) : F->FR, R->RB, B->BL, L->LF

void insertionDroite(int X) {   // arete au-dessus de X -> slot droit
  int rx = voisinDroit(X);
  moveFace(U, 1); moveFace(rx, 1); moveFace(U, 3); moveFace(rx, 3);
  moveFace(U, 3); moveFace(X, 3); moveFace(U, 1); moveFace(X, 1);
}
void insertionGauche(int X) {   // arete au-dessus de X -> slot gauche
  int lx = voisinGauche(X);
  moveFace(U, 3); moveFace(lx, 3); moveFace(U, 1); moveFace(lx, 1);
  moveFace(U, 1); moveFace(X, 1); moveFace(U, 3); moveFace(X, 3);
}

bool areteMilieuOK(int f) {
  int b = voisinDroit(f);
  return cube[MSL[f][0]] == f && cube[MSL[f][1]] == b;
}

void etageMilieu() {
  const int ordre[4] = {F, R, B, L};
  for (int i = 0; i < 4; i++) {
    int a = ordre[i], b = voisinDroit(a);
    for (int garde = 0; garde < 16 && !areteMilieuOK(a); garde++) {
      int s1, s2;
      findEdge(a, b, s1, s2);
      int f1 = s1 / 9, f2 = s2 / 9;
      if (f1 == U || f2 == U) {
        // Tourner U jusqu'à ce que l'autocollant latéral coïncide avec son centre
        int cote, autre;
        while (true) {
          findEdge(a, b, s1, s2);
          if (s1 / 9 == U) { cote = s2; autre = a; }   // couleur a sur U, b sur le cote
          else             { cote = s1; autre = b; }   // couleur b sur U, a sur le cote
          if (cube[cote] == cote / 9) break;
          moveFace(U, 1);
        }
        int X = cote / 9;
        if (autre == voisinDroit(X)) insertionDroite(X);
        else                         insertionGauche(X);
      } else {
        // Au milieu, mauvais slot ou retournée : éjecter puis réinsérer
        int p = (voisinDroit(f1) == f2) ? f1 : f2;
        insertionDroite(p);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 4 : croix jaune (face du haut)
// ---------------------------------------------------------------------------
bool croixJauneOK() {
  return cube[1] == U && cube[3] == U && cube[5] == U && cube[7] == U;
}
void algoO()  { moveFace(F,1); moveFace(R,1); moveFace(U,1); moveFace(R,3); moveFace(U,3); moveFace(F,3); } // F R U R' U' F'
void algoO2() { moveFace(F,1); moveFace(U,1); moveFace(R,1); moveFace(U,3); moveFace(R,3); moveFace(F,3); } // F U R U' R' F'

void croixJaune() {
  for (int garde = 0; garde < 8 && !croixJauneOK(); garde++) {
    // slots USL : 0=UF(U7) 1=UR(U5) 2=UB(U1) 3=UL(U3)
    bool y[4] = { cube[7] == U, cube[5] == U, cube[1] == U, cube[3] == U };
    int slots[2], n = 0;
    for (int s = 0; s < 4; s++) if (y[s] && n < 2) slots[n++] = s;
    int k = (y[0]?1:0) + (y[1]?1:0) + (y[2]?1:0) + (y[3]?1:0);
    if (k == 0) { algoO(); continue; }                      // point
    // ordre cyclique autour de U = ordre des slots : UF,UR,UB,UL
    int d = (slots[1] - slots[0] + 4) % 4;
    bool adjacente = (d == 1 || d == 3);
    if (k == 2 && adjacente) {
      // L : ramener les deux branches en arrière-gauche (UB et UL)
      while (!(cube[1] == U && cube[3] == U)) moveFace(U, 1);
      algoO2();
    } else {
      // Ligne : la mettre à l'horizontale (UL et UR)
      while (!(cube[3] == U && cube[5] == U)) moveFace(U, 1);
      algoO();
    }
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 5 : permutation des arêtes jaunes
// ---------------------------------------------------------------------------
// Décalage de s positions autour de l'axe haut/bas (rotation du cube entier)
int decalageFace(int f, int s) {
  const int cyc[4] = {F, L, B, R};   // F->L->B->R->F
  int i = (f == F) ? 0 : (f == L) ? 1 : (f == B) ? 2 : 3;
  return cyc[(i + s) % 4];
}

static const uint8_t USL[4][2] = {{7,19},{5,10},{1,46},{3,37}}; // UF UR UB UL
static const int SCC[4] = {F, R, B, L};

bool areteUAppariee(int s) { return cube[USL[s][1]] == SCC[s]; }

int contenuAreteU(int s) {  // 0=UF 1=UR 2=UB 3=UL
  int a = cube[USL[s][0]], b = cube[USL[s][1]];
  int cote = (a == U) ? b : a;
  return (cote == F) ? 0 : (cote == R) ? 1 : (cote == B) ? 2 : 3;
}

void sune() {  // R U R' U R U2 R'
  moveFace(R,1); moveFace(U,1); moveFace(R,3);
  moveFace(U,1); moveFace(R,1); moveFace(U,2); moveFace(R,3);
}

// "R U R' U R U2 R' U" décalé de s positions (fixe la paire adjacente y^s({UR,UB}))
void permAretes(int s) {
  int rr = decalageFace(R, s);
  moveFace(rr,1); moveFace(U,1); moveFace(rr,3); moveFace(U,1);
  moveFace(rr,1); moveFace(U,2); moveFace(rr,3); moveFace(U,1);
}

void permuterAretesJaunes() {
  for (int garde = 0; garde < 16; garde++) {
    int m0 = 0;
    for (int s = 0; s < 4; s++) if (areteUAppariee(s)) m0++;
    if (m0 >= 4) return;
    int bestR = 0, bestM = -1;
    for (int r = 0; r < 4; r++) {
      int m = 0;
      for (int s = 0; s < 4; s++) if (areteUAppariee(s)) m++;
      if (m > bestM) { bestM = m; bestR = r; }
      moveFace(U, 1);
    }
    for (int r = 0; r < bestR; r++) moveFace(U, 1);
    if (bestM >= 4) return;
    if (bestM == 2) {
      int m1 = -1, m2 = -1;
      for (int s = 0; s < 4; s++) if (areteUAppariee(s)) { if (m1 < 0) m1 = s; else m2 = s; }
      int diff = (m2 - m1 + 4) % 4;
      if (diff == 1 || diff == 3) {
        // Adjacentes : conjugué qui fixe cette paire et échange les deux autres
        int s = (m1 == 1 && m2 == 2) ? 0 : (m1 == 0 && m2 == 1) ? 1 :
                (m1 == 0 && m2 == 3) ? 2 : 3;
        permAretes(s);
      } else {
        permAretes(0);                    // opposées -> devient un 3-cycle
      }
    } else {
      sune();                             // 0 ou 1 appariée : on relance
    }
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 6 : permutation des coins jaunes
// ---------------------------------------------------------------------------
static const uint8_t CUS[4][3] = {{8,20,9},{2,11,45},{0,47,36},{6,38,18}}; // UFR URB UBL ULF

int contenuCoinU(int p) {   // 0=UFR 1=URB 2=UBL 3=ULF
  int v[3] = { cube[CUS[p][0]], cube[CUS[p][1]], cube[CUS[p][2]] };
  int lat[2], n = 0;
  for (int i = 0; i < 3; i++) if (v[i] != U) lat[n++] = v[i];
  int x = lat[0], y = lat[1];
  if ((x == F && y == R) || (x == R && y == F)) return 0;
  if ((x == R && y == B) || (x == B && y == R)) return 1;
  if ((x == B && y == L) || (x == L && y == B)) return 2;
  return 3;
}

// "U R U' L' U R' U' L" décalé de s positions autour de l'axe haut/bas
void permCoins(int s) {
  int rr = decalageFace(R, s), ll = decalageFace(L, s);
  moveFace(U,1); moveFace(rr,1); moveFace(U,3); moveFace(ll,3);
  moveFace(U,1); moveFace(rr,3); moveFace(U,3); moveFace(ll,1);
}

void permuterCoinsJaunes() {
  for (int garde = 0; garde < 10; garde++) {
    int fixe = -1, n = 0;
    for (int p = 0; p < 4; p++)
      if (contenuCoinU(p) == p) { n++; if (fixe < 0) fixe = p; }
    if (n >= 4) return;
    int s = (fixe < 0) ? 0 : (fixe == 0) ? 0 : (fixe == 1) ? 3 : (fixe == 2) ? 2 : 1;
    permCoins(s);
  }
}

// ---------------------------------------------------------------------------
// ÉTAPE 7 : orientation des coins jaunes
// ---------------------------------------------------------------------------
void orienterCoinsJaunes() {
  for (int i = 0; i < 4; i++) {
    int garde = 0;
    while (cube[8] != U && garde++ < 6) {   // coin avant-droit
      moveFace(R, 3); moveFace(D, 3); moveFace(R, 1); moveFace(D, 1);  // R' D' R D
    }
    // tous orientés ? inutile de tourner U davantage
    bool tous = true;
    for (int p = 0; p < 4; p++) if (cube[CUS[p][0]] != U) tous = false;
    if (tous) break;
    moveFace(U, 1);
  }
  for (int g = 0; g < 4 && !cubeResolu(); g++) moveFace(U, 1);
}

// ---------------------------------------------------------------------------
// Solveur complet
// ---------------------------------------------------------------------------
void resoudre() {
  histLen = 0;
  croixBlanche();
  coinsBlancs();
  etageMilieu();
  croixJaune();
  permuterAretesJaunes();
  permuterCoinsJaunes();
  orienterCoinsJaunes();
}

// ---------------------------------------------------------------------------
// Mélange aléatoire
// ---------------------------------------------------------------------------
#ifdef ARDUINO
int alea(int n) { return random(n); }
#else
int alea(int n) { return rand() % n; }
#endif

void melanger(int nb) {
  int dernier = -1;
  for (int i = 0; i < nb; i++) {
    int f;
    do { f = alea(6); } while (f == dernier);
    dernier = f;
    moveFace(f, 1 + alea(3));
  }
}

// ---------------------------------------------------------------------------
// Affichage (patron déplié) sur le moniteur série
// ---------------------------------------------------------------------------
void afficherCube() {
  Serial.printf("\n        %c %c %c\n", CAR_COUL[cube[0]], CAR_COUL[cube[1]], CAR_COUL[cube[2]]);
  Serial.printf("        %c %c %c\n", CAR_COUL[cube[3]], CAR_COUL[cube[4]], CAR_COUL[cube[5]]);
  Serial.printf("        %c %c %c\n", CAR_COUL[cube[6]], CAR_COUL[cube[7]], CAR_COUL[cube[8]]);
  for (int r = 0; r < 3; r++) {
    Serial.printf("%c %c %c  %c %c %c  %c %c %c  %c %c %c\n",
      CAR_COUL[cube[36 + r * 3]], CAR_COUL[cube[37 + r * 3]], CAR_COUL[cube[38 + r * 3]],
      CAR_COUL[cube[18 + r * 3]], CAR_COUL[cube[19 + r * 3]], CAR_COUL[cube[20 + r * 3]],
      CAR_COUL[cube[9 + r * 3]],  CAR_COUL[cube[10 + r * 3]], CAR_COUL[cube[11 + r * 3]],
      CAR_COUL[cube[45 + r * 3]], CAR_COUL[cube[46 + r * 3]], CAR_COUL[cube[47 + r * 3]]);
  }
  Serial.printf("        %c %c %c\n", CAR_COUL[cube[27]], CAR_COUL[cube[28]], CAR_COUL[cube[29]]);
  Serial.printf("        %c %c %c\n", CAR_COUL[cube[30]], CAR_COUL[cube[31]], CAR_COUL[cube[32]]);
  Serial.printf("        %c %c %c\n", CAR_COUL[cube[33]], CAR_COUL[cube[34]], CAR_COUL[cube[35]]);
  Serial.printf("\n");
}

void afficherHistorique(int debut) {
  for (int i = debut; i < histLen; i++) {
    int f = hist[i] / 4, q = hist[i] % 4;
    Serial.printf("%c%s ", LETTRE[f], q == 1 ? "" : (q == 2 ? "2" : "'"));
  }
  Serial.printf("\n");
}

// ---------------------------------------------------------------------------
// PONT SOLVER <-> CUBE LED
// ---------------------------------------------------------------------------
// Faces cube LED : 0=dessus 1=devant 2=dessous 3=derrière 4=gauche 5=droite
// Faces solveur  : 0=U 1=R 2=F 3=D 4=L 5=B
const uint8_t FACE_SOLVER_VERS_CUBE[6] = {0, 5, 1, 2, 4, 3} ;
// rot(face, 1) = sens horaire vu de l'extérieur = mouvement solveur q=1 (U,R,F...)
// rot(face, 2) = sens anti-horaire = mouvement solveur q=3 (U',R',...)

#ifdef ARDUINO
#define TEMPO_MS       1000  // pause entre 2 quarts de tour : RESOLUTION
#define TEMPO_MELANGE  300  // pause entre 2 quarts de tour : MELANGE
#else
#define TEMPO_MS       0    // sur PC : tests accélérés
#define TEMPO_MELANGE  0
#endif
#define NB_MELANGE  25      // nombre de mouvements du mélange

enum { MODE_SOLVER, MODE_MANUEL } ;
uint8_t mode = MODE_SOLVER ;                // mode par défaut au démarrage
#define CODE_SWITCH 99           // valeur retour de detec_rot : "basculer de mode"

bool demandeFini = false ;                  // commande 'R' reçue pendant une animation
bool autoReplay = false ;                   // 'L' : relancer une résolution 3 s après la fin
bool pasAPas = false ;                      // 'P' : résolution coup par coup

// Réglages du son pilotés par la télécommande
bool sonActif = true ;                      // 'N' : son ON/OFF
bool musiqueAleatoire = true ;              // 'A' : musique de fin aléatoire ON/OFF
volatile uint8_t morceauRecu = 0 ;          // index reçu avec 'T' (rempli par le callback)
uint8_t morceauChoisi = 0 ;                 // 'T'+i : morceau final imposé (0..6)

// Noms des 7 morceaux (musique de fin de résolution) ; affichés sur le moniteur
// série et transmis à la télécommande par une commande spéciale.
const char *NOMS_MUS[7] = { "Big Ben", "Rule Britannia", "Ode a la joie",
                            "Toccata BWV 565", "Passacaille BWV 582",
                            "Air du veilleur BWV 645", "Carmina Burana" } ;

// ---------------------------------------------------------------------------
// TELECOMMANDE ESP-NOW (emetteur : M5Stack Atom Matrix / AtomS3)
// ---------------------------------------------------------------------------
// Un octet reçu = une commande :
//   'M' = basculer mode solver <-> manuel
//   'R' = remettre le cube en position finie
//   'S' = nouveau mélange + résolution
//   'L' = boucle auto ON/OFF (nouvelle résolution 3 s après la fin)
//   'P' = mode pas-à-pas ON/OFF
//   '+' = avancer d'un coup (pas-à-pas)
//   '-' = reculer d'un coup (pas-à-pas)
//   'N' = son ON/OFF (musique de fin + bips)
//   'A' = musique de fin aléatoire ON/OFF
//   'T' = choisir le morceau final (2e octet = index 0..6)
#define CMD_AUCUN    0
#define CMD_MODE     'M'
#define CMD_FINI     'R'
#define CMD_MELANGE  'S'
#define CMD_AUTO     'L'      // boucle auto : relancer une résolution après 3 s
#define CMD_PASAPAS  'P'      // pas-à-pas ON/OFF
#define CMD_AVANCE   '+'      // pas-à-pas : avancer d'un coup
#define CMD_RECULE   '-'      // pas-à-pas : reculer d'un coup
#define CMD_SON      'N'      // son ON/OFF
#define CMD_ALEA     'A'      // musique de fin aléatoire ON/OFF
#define CMD_MORCEAU  'T'      // choisir le morceau (2e octet = index 0..6)

volatile uint8_t cmdEspNow = CMD_AUCUN ;    // rempli par le callback WiFi

// Résultat d'une pause surveillée
#define PAUSE_RIEN     0
#define PAUSE_MANUEL   1    // BP1 ou 'M' : passer en mode manuel
#define PAUSE_MELANGE  2    // 'S' : abandonner le cycle et relancer un mélange
#define PAUSE_FINI     3    // 'R' : remettre le cube en position finie

#ifdef ARDUINO
#include <WiFi.h>
#include <esp_now.h>

// Signature du callback selon la version du coeur arduino-esp32
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecu(const esp_now_recv_info *info, const uint8_t *data, int len)
#else
void onEspNowRecu(const uint8_t *mac, const uint8_t *data, int len)
#endif
{
  if(len >= 1)
  {
    uint8_t c = data[0] ;
    if(c == CMD_MODE || c == CMD_FINI || c == CMD_MELANGE ||
       c == CMD_AUTO || c == CMD_PASAPAS || c == CMD_AVANCE || c == CMD_RECULE ||
       c == CMD_SON || c == CMD_ALEA)
      cmdEspNow = c ;
    else if(c == CMD_MORCEAU && len >= 2)      // 'T' + index du morceau
    {
      morceauRecu = data[1] % 7 ;
      cmdEspNow = c ;
    }
  }
}

void initEspNow()
{
  WiFi.mode(WIFI_STA) ;
  WiFi.disconnect() ;
  if(esp_now_init() != ESP_OK)
  {
    Serial.println("ESP-NOW : echec d'initialisation") ;
    return ;
  }
  esp_now_register_recv_cb(onEspNowRecu) ;
  Serial.printf("ESP-NOW pret (telecommande). MAC du cube : %s\n", WiFi.macAddress().c_str()) ;
}
#endif

// File de commandes de test (PC uniquement) : simule la télécommande
#ifndef ARDUINO
static uint8_t fileCmd[1024] ;
static int nCmd = 0, teteCmd = 0 ;
void pousseCmd(uint8_t c) { if(nCmd < (int)sizeof(fileCmd)) fileCmd[nCmd++] = c ; }
void videCmd() { nCmd = 0 ; teteCmd = 0 ; }
#endif

// Lit et efface la commande reçue (0 = aucune) ; sur PC : file de test.
// Les commandes de réglage du son ('N', 'A', 'T'+index) sont consommées
// ici, de façon transparente pour tous les appelants.
uint8_t lireCommande()
{
  while(true)
  {
    uint8_t c ;
#ifndef ARDUINO
    if(teteCmd >= nCmd) return 0 ;
    c = fileCmd[teteCmd++] ;
#else
    if(cmdEspNow == CMD_AUCUN) return 0 ;
    c = cmdEspNow ;
    cmdEspNow = CMD_AUCUN ;
#endif
    if(c == CMD_SON)
    {
      sonActif = !sonActif ;
      Serial.printf("Son %s\n", sonActif ? "ON" : "OFF") ;
      continue ;
    }
    if(c == CMD_ALEA)
    {
      musiqueAleatoire = !musiqueAleatoire ;
      Serial.printf("Musique aleatoire %s\n", musiqueAleatoire ? "ON" : "OFF") ;
      continue ;
    }
    if(c == CMD_MORCEAU)
    {
      morceauChoisi = morceauRecu ;
      musiqueAleatoire = false ;
      Serial.printf("Morceau final impose : %s\n", NOMS_MUS[morceauChoisi]) ;
      continue ;
    }
    return c ;
  }
}


// Son "clack" sur le buzzer (piézo passif) : salve carrée courte
#define CLACK_CYCLES   6
#define CLACK_DEMI_US  700
void clack()
{
  for(uint8_t I=0; I<CLACK_CYCLES; I++)
  {
    digitalWrite(B_BUZ, HIGH) ;
    delayMicroseconds(CLACK_DEMI_US) ;
    digitalWrite(B_BUZ, LOW) ;
    delayMicroseconds(CLACK_DEMI_US) ;
  }
}
// Note de musique : onde carrée à freqHz pendant dureeMs (0 = silence)
void bip(int freqHz, int dureeMs)
{
  if(freqHz <= 0) { delay(dureeMs) ; return ; }
  uint32_t demiUs = 500000UL / freqHz ;
  uint32_t t0 = millis() ;
  while(millis() - t0 < (uint32_t)dureeMs)
  {
    digitalWrite(B_BUZ, HIGH) ;
    delayMicroseconds(demiUs) ;
    digitalWrite(B_BUZ, LOW) ;
    delayMicroseconds(demiUs) ;
  }
}
// Vrai si le bouton est vraiment pressé (anti-rebond)
bool boutonStable(uint8_t broche)
{
  delay(25) ;
  return (digitalRead(broche) == LOW) ;
}

// Pause découpée qui surveille BP1 ET les commandes ESP-NOW.
// 'L' (boucle auto) et 'P' (pas-à-pas) sont traités comme des interrupteurs
// ON/OFF pris en compte immédiatement, sans interrompre la pause.
uint8_t pauseSurveillee(uint16_t ms)
{
  uint32_t t0 = millis() ;
  while(millis() - t0 < ms)
  {
    if(digitalRead(B_BP1)==LOW && boutonStable(B_BP1)) return PAUSE_MANUEL ;
    uint8_t c = lireCommande() ;
    if(c == CMD_MODE)    return PAUSE_MANUEL ;
    if(c == CMD_MELANGE) return PAUSE_MELANGE ;
    if(c == CMD_FINI)    return PAUSE_FINI ;
    if(c == CMD_AUTO)    { autoReplay = !autoReplay ; Serial.printf("Boucle auto %s\n", autoReplay ? "ON" : "OFF") ; }
    if(c == CMD_PASAPAS) { pasAPas = !pasAPas ; Serial.printf("Pas-a-pas %s\n", pasAPas ? "ON" : "OFF") ; }
    delay(5) ;
  }
  return PAUSE_RIEN ;
}

// Pause simple : true si demande de passage en mode manuel
bool pauseBP(uint16_t ms)
{
  return pauseSurveillee(ms) == PAUSE_MANUEL ;
}

//----------------------------------------------------------------------------------

void affiche()
{
#ifdef ARDUINO
  for(int J=0; J<NB_FACE; J++)
  {
    for(int I=0; I<NB_CASE; I++)
    {
      FACES_PIX[J]->setPixelColor(I,CUBE[J][I]) ;
    }
    FACES_PIX[J]->show() ;
    delay(10);
  }
#endif
}

void init_all_aff()
{
#ifdef ARDUINO
    for(int I=0; I<NB_FACE; I++)
    {
    FACES_PIX[I]->begin() ;
    delay(100) ;
    FACES_PIX[I]->clear() ;

    FACES_PIX[I]->setBrightness(LUM);
    FACES_PIX[I]->show() ;
    delay(100) ;
    }
#endif
}

void init_centre()
{
    for(int K=0; K<NB_FACE; K++)
    {
     for(int I=0; I<NB_CASE; I++)
      {
        CUBE[K][I] = NOIR ;
      }
    }
     for(int I=0; I<NB_FACE; I++)
    {
        CUBE[I][NB_CASE-1] = COULEUR[I];
        CUBE[I][NB_CASE-2] = COULEUR[I];
    }
}

// Éclaircit une couleur en doublant chaque canal (teinte identique, plus lumineux).
// Utilisé pour les 2 LED centrales de chaque face, plus visibles que l'anneau.
// (setBrightness(LUM) étant global, on ne peut pas régler LED par LED :
// on amplifie la valeur de la couleur, l'affichage reste limité par LUM.)
#define GAIN_CENTRE 2   // facteur d'éclaircissement des LED centrales (1 = identique)
uint32_t coulClaire(uint32_t c)
{
  uint8_t r = (uint8_t)(c >> 16) ;
  uint8_t g = (uint8_t)(c >> 8) ;
  uint8_t b = (uint8_t)c ;
  r = (r * GAIN_CENTRE > 255) ? 255 : (uint8_t)(r * GAIN_CENTRE) ;
  g = (g * GAIN_CENTRE > 255) ? 255 : (uint8_t)(g * GAIN_CENTRE) ;
  b = (b * GAIN_CENTRE > 255) ? 255 : (uint8_t)(b * GAIN_CENTRE) ;
  return ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b ;
}

void init_cube_fini()
{

    for(int K=0; K<NB_FACE; K++)
    {
     for(int I=0; I<NB_CASE; I++)
      {
        CUBE[K][I] = COULEUR[K] ;
      }
     // les 2 LED centrales (idx 8 et 9) : même couleur, plus lumineuses
     CUBE[K][NB_CASE-1] = coulClaire(COULEUR[K]) ;
     CUBE[K][NB_CASE-2] = coulClaire(COULEUR[K]) ;
    }
}

void rot(uint8_t FACE, uint8_t SENS)
{
    for(int J=0; J<NB_FACE; J++)
    {
          for(int I=0; I<NB_LED; I++)
          {
            CUBEP[J][I] = CUBE[J][I] ;
          }
    }
  if(SENS == 1)
  {
    //changement face
     for(int J=0; J<NB_COTE; J++)
    {
          for(int I=0; I<NB_LC; I++)
          {
            CUBE[FACE][COTE[(J+1+DEC_COTE[FACE])%NB_COTE][I]] = CUBEP[FACE][COTE[(J+DEC_COTE[FACE])%NB_COTE][I]] ;
          }
    }

      // changement cotés extérieurs
    for(int J=0; J<NB_COTE; J++)
    {
          for(int I=0; I<NB_LC; I++)
          {
            CUBE[RF[FACE][(J+1)%NB_COTE][0]][COTE[(RF[FACE][(J+1)%NB_COTE][1]+DEC_COTE[RF[FACE][(J+1)%NB_COTE][0]])%NB_COTE][I]] = CUBEP[RF[FACE][J][0]][COTE[(RF[FACE][J][1]+DEC_COTE[RF[FACE][J][0]])%NB_COTE][I]] ;
          }
    }

  }
  else if(SENS == 2)
  {
     //changement face
     for(int J=0; J<NB_COTE; J++)
    {
          for(int I=0; I<NB_LC; I++)
          {
            CUBE[FACE][COTE[(J+DEC_COTE[FACE])%NB_COTE][I]] = CUBEP[FACE][COTE[(J+1+DEC_COTE[FACE])%NB_COTE][I]] ;
          }
    }
    //changement cotés extérieur

    for(int J=0; J<NB_COTE; J++)
    {
          for(int I=0; I<NB_LC; I++)
          {
            CUBE[RF[FACE][J][0]][COTE[(RF[FACE][J][1]+DEC_COTE[RF[FACE][J][0]])%NB_COTE][I]] = CUBEP[RF[FACE][(J+1)%NB_COTE][0]][COTE[(RF[FACE][(J+1)%NB_COTE][1]+DEC_COTE[RF[FACE][(J+1)%NB_COTE][0]])%NB_COTE][I]] ;
          }
    }

  }
  else
  {
    Serial.println("rotation fausse -> plantage") ;
  }
}

//----------------------------------------------------------------------------------
// détection d'une rotation physique d'une face (capteurs magnétiques)
// retourne SENS + 10*NFACE ; CODE_SWITCH si BP2 demande le mode solver
// BP2 est surveillé dans TOUTES les boucles et des garde-fous de temps
// évitent tout blocage si une face reste posée sur un capteur.
//----------------------------------------------------------------------------------
uint8_t detec_rot()
{
  uint8_t SENS ;
  uint8_t NFACE =0 ;
  bool L, R ;
  uint16_t C ;
  uint32_t T ;

  while(1)
  {
    if(digitalRead(B_BP2)==LOW && boutonStable(B_BP2))
    {
      mode = MODE_SOLVER ;
      return CODE_SWITCH ;
    }
    if(digitalRead(B1_FACE[NFACE])==1)
    {
      break ;
    }
    NFACE = (NFACE+1)%NB_FACE ;
  }
  Serial.println(NFACE) ;
  C = 0 ;
  L = digitalRead(B1_FACE[NFACE]) ;
  while(L==1)
  {
    L = digitalRead(B1_FACE[NFACE]) ;
    R = digitalRead(B2_FACE[NFACE]) ;
    if(R==0)
    {
      T = millis() ;
      while(L==1)
      {
        L = digitalRead(B1_FACE[NFACE]) ;
        if(digitalRead(B_BP2)==LOW && boutonStable(B_BP2))
        {
          mode = MODE_SOLVER ;
          return CODE_SWITCH ;
        }
        if(millis() - T > 3000)
        {
          return 0 ;
        }
      }
      break ;
    }
    else
    {
     C++ ;
     delay(1) ;
     if(digitalRead(B_BP2)==LOW && boutonStable(B_BP2))
     {
       mode = MODE_SOLVER ;
       return CODE_SWITCH ;
     }
     if(C >= SH_H)
     {
       return 0 ;
     }
    }
  }
  #ifdef DEBUG
  Serial.println(C) ;
  #endif

  delay(1) ;

  if(C>SH_B && C<SH_H)
  {
    SENS = 1 + 10*NFACE ;
  }
  else if(C>=SA_B && C<SA_H)
  {
    SENS = 2 + 10*NFACE ;
  }
  else
  {
    SENS = 0 ;
  }
  return(SENS) ;
}

// ---------------------------------------------------------------------------
// ANIMATION DES MOUVEMENTS DU SOLVER SUR LES LEDS
// ---------------------------------------------------------------------------
// Rejoue un mouvement solveur (face, q) sur le cube LED (sans toucher au
// modèle interne) : rot() + affiche() + clack() par quart de tour.
// tempo = pause entre 2 quarts de tour (TEMPO_MELANGE ou TEMPO_MS).
// Retourne false si BP1 a demandé le passage en mode manuel.
bool animerMouvement(uint8_t f, uint8_t q, uint16_t tempo)
{
  uint8_t fc   = FACE_SOLVER_VERS_CUBE[f] ;
  uint8_t sens = (q == 3) ? 2 : 1 ;       // q=1,2 -> horaire ; q=3 -> anti-horaire
  uint8_t nb   = (q == 2) ? 2 : 1 ;       // demi-tour = 2 quarts de tour
  for(uint8_t I=0; I<nb; I++)
  {
    rot(fc, sens) ;
    affiche() ;
    clack() ;
     uint8_t p = pauseSurveillee(tempo) ;
    if(p == PAUSE_MANUEL)  { mode = MODE_MANUEL ; return false ; }   // BP1 ou 'M'
    if(p == PAUSE_MELANGE) return false ;                            // 'S' : nouveau cycle
    if(p == PAUSE_FINI)    { demandeFini = true ; return false ; }   // 'R' : position finie
  }
  return true ;
}


// ---------------------------------------------------------------------------
// MUSIQUES DE VICTOIRE : 7 mélodies, une choisie au hasard à chaque cube résolu
// ---------------------------------------------------------------------------
// Lecteur générique : joue n notes (0 = silence), interruptible par BP1
void jouerNotes(const int *NOTE, const int *DUREE, int n)
{
  for(int i=0; i<n; i++)
  {
    bip(NOTE[i], DUREE[i]) ;
    delay(20) ;                                // petite pause (frappe)
    if(digitalRead(B_BP1)==LOW && boutonStable(B_BP1)) { mode = MODE_MANUEL ; return ; }
  }
}

// 1. Big Ben (carillon de Westminster) : Mi Do Ré Sol / Sol Ré Mi Do
static const int M1_NOTE[8]  = {330, 262, 294, 196, 196, 294, 330, 262} ;
static const int M1_DUREE[8] = {400, 400, 400, 800, 400, 400, 400, 800} ;

// 2. Rule Britannia (Thomas Arne, 1740) : le refrain, transcrit du manuscrit
//    William Clarke (1858, ré majeur), transposé une octave au-dessus
static const int M2_NOTE[25]  = {587, 587, 440, 494, 392,   0,  587, 784, 740, 659, 587, 554,   0, 659,
                                 880, 784, 740, 587, 784, 659, 440, 587, 440, 659, 587} ;
static const int M2_DUREE[25] = {300, 220,  80, 150, 300, 150, 150, 150, 150, 150, 300, 100, 150, 150,
                                 300, 300, 150, 150, 150, 150, 150, 150, 300, 300, 600} ;

// 3. Ode à la joie (Beethoven, 9e symphonie)
static const int M3_NOTE[15]  = {330, 330, 349, 392, 392, 349, 330, 294, 262, 262, 294, 330, 330, 294, 294} ;
static const int M3_DUREE[15] = {250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 375, 125, 500} ;

// 4. Toccata et fugue en re mineur (J.S. Bach, BWV 565) : la celebre ouverture.
//    Trois florileges descendants (mordent sur le La : A5, A4 puis A3), chacun
//    suivi de la gamme rapide G-F-E-D-C#-D (ou du tour E-F-C#-D pour le 2e).
//    Transcrit du fichier LilyPond/MIDI Mutopia (edition Peters) ; le mordent
//    est simule par une grace note au demi-ton superieur (Si bemol = 932 Hz)
//    et les 64es du manuscrit sont jouees ~60 ms (limite du piezo).
static const int M4_NOTE[27]  = {932, 880,   0, 784, 698, 659, 587, 554, 587,
                                   0, 932, 440,   0, 330, 349, 277, 294,
                                   0, 932, 220,   0, 392, 349, 330, 294, 277, 294} ;
static const int M4_DUREE[27] = { 50, 250,  80,  60,  60,  60,  60, 110, 250,
                                 150,  50, 220,  80,  70,  70,  70, 200,
                                 150,  50, 250,  80,  60,  60,  60,  60, 110, 450} ;

// 5. Passacaglia en do mineur (J.S. Bach, BWV 582) : le theme complet de la
//    pedale (anacrouse + 8 mesures, 15 notes), transcrit du fichier LilyPond
//    Mutopia (edition Peters) et transpose +2 octaves pour le piezo :
//    c | g es | f g | as f | g d | es h | c f | g. | c c'
static const int M5_NOTE[16]  = {523, 784, 622, 698, 784, 831, 698, 784,
                                 587, 622, 494, 523, 349, 784, 523, 1047} ;
static const int M5_DUREE[16] = {300, 600, 300, 600, 300, 600, 300, 600,
                                 300, 600, 300, 600, 300, 900, 600,  300} ;

// 6. "L'air du veilleur" = Wachet auf, ruft uns die Stimme (J.S. Bach, BWV 645,
//    "Zion hört die Wächter singen", 4e mouvement de la cantate BWV 140).
//    Cantus firmus du choral (main gauche, edition Bach-Gesellschaft via
//    Mutopia), phrases 1 et 2, transpose +1 octave pour le piezo :
//    es g bes bes bes bes c bes | bes es bes es f g f es d c bes c bes
static const int M6_NOTE[21]  = {311, 392, 466, 466, 466, 466, 523, 466,
                                 466, 622, 466, 622, 698, 784, 698, 622,
                                 587, 523, 466, 523, 466} ;
static const int M6_DUREE[21] = {400, 400, 400, 400, 400, 400, 800, 400,
                                 400, 400, 400, 200, 200, 400, 600, 200,
                                 400, 300,  50,  50, 800} ;

// 7. Carmina Burana - "O Fortuna" (Carl Orff, 1936) : le celebre choeur en
//    re mineur. Theme vocal transcrit du modele letter-notes (grille qui
//    reproduit l'edition pour piano) : "O Fortuna" = Mi Fa Re, "velut luna"
//    = Re Do Do Re, "statu variabilis" = Fa Mi Fa Mi Mi Fa. La 2e partie
//    ("nunc obdurat et tunc curat") est posee une octave plus bas, comme
//    dans l'original, avant la reprise finale du theme.
static const int M7_NOTE[38]  = {659, 698, 587,   0,
                                 587, 523, 523, 587,   0,
                                 698, 659, 698, 659, 659, 698,   0,
                                 440, 440, 392, 392,   0,
                                 440, 440, 392, 349, 392,   0,
                                 330, 294, 349, 349, 349, 330, 330,   0,
                                 659, 698, 587} ;
static const int M7_DUREE[38] = {300, 150, 550, 100,
                                 150, 150, 150, 550, 100,
                                 150, 150, 150, 150, 150, 550, 100,
                                 300, 150, 150, 300,  50,
                                 300, 150, 150, 150, 300,  50,
                                 300, 150, 150, 300, 150, 150, 300,  50,
                                 300, 150, 800} ;

// Vérifications (PC) : chaque mélodie a autant de durées que de notes
#ifndef ARDUINO
static_assert(sizeof(M1_NOTE)  == sizeof(M1_DUREE),  "M1") ;
static_assert(sizeof(M2_NOTE)  == sizeof(M2_DUREE),  "M2") ;
static_assert(sizeof(M3_NOTE)  == sizeof(M3_DUREE),  "M3") ;
static_assert(sizeof(M4_NOTE)  == sizeof(M4_DUREE),  "M4") ;
static_assert(sizeof(M5_NOTE)  == sizeof(M5_DUREE),  "M5") ;
static_assert(sizeof(M6_NOTE)  == sizeof(M6_DUREE),  "M6") ;
static_assert(sizeof(M7_NOTE)  == sizeof(M7_DUREE),  "M7") ;
#endif

// Joue le morceau m (0..6), interruptible par BP1
void jouerMusique(int m)
{
  if(m < 0 || m > 6) m = 0 ;
  Serial.printf("Musique : %s\n", NOMS_MUS[m]) ;
  switch(m)
  {
    case 0 : jouerNotes(M1_NOTE, M1_DUREE, 8)  ; break ;
    case 1 : jouerNotes(M2_NOTE, M2_DUREE, 25) ; break ;
    case 2 : jouerNotes(M3_NOTE, M3_DUREE, 15) ; break ;
    case 3 : jouerNotes(M4_NOTE, M4_DUREE, 27) ; break ;
    case 4 : jouerNotes(M5_NOTE, M5_DUREE, 16) ; break ;
    case 5 : jouerNotes(M6_NOTE, M6_DUREE, 21) ; break ;
    case 6 : jouerNotes(M7_NOTE, M7_DUREE, 38) ; break ;
  }
}

// Musique de fin : aléatoire, ou le morceau choisi par la télécommande
void jouerMusiqueAleatoire()
{
  jouerMusique(alea(7)) ;
}

// Musique jouée quand le cube est résolu, selon les réglages du menu son :
//   son coupé            -> silence
//   musique aléatoire ON -> un morceau parmi 7 au hasard
//   musique aléatoire OFF-> le morceau imposé par 'T'+index
void jouerMusiqueFin()
{
  if(!sonActif) { Serial.printf("Son coupe : pas de musique.\n") ; return ; }
  if(musiqueAleatoire) jouerMusiqueAleatoire() ;
  else                 jouerMusique(morceauChoisi) ;
}

// ---------------------------------------------------------------------------
// MACHINE À ÉTATS : LES DEUX MODES
// ---------------------------------------------------------------------------
static const char *NOMS_ETAPES[7] = {
  "1. Croix blanche", "2. Coins blancs", "3. Tranche du milieu",
  "4. Croix jaune", "5. Permutation aretes jaunes",
  "6. Permutation coins jaunes", "7. Orientation coins jaunes"
} ;

// ---------------------------------------------------------------------------
// COMPTE À REBOURS DE LA BOUCLE AUTO (3 s avant une nouvelle résolution)
// Retourne false = temps écoulé -> l'appelant lance un nouveau cycle
// Retourne true  = une autre demande a été faite (manuel / mélange / fini / annulée)
// ---------------------------------------------------------------------------
bool compteReboursAuto()
{
  Serial.printf("Nouvelle resolution dans 3 s ('L' pour arreter la boucle auto)...\n") ;
  for(int s=0; s<3; s++)
  {
    uint8_t p = pauseSurveillee(1000) ;
    if(p == PAUSE_MANUEL)  { mode = MODE_MANUEL ; return true ; }
    if(p == PAUSE_MELANGE) return true ;
    if(p == PAUSE_FINI)    { demandeFini = true ; return true ; }
    if(!autoReplay) { Serial.printf("Boucle auto annulee.\n") ; return true ; }
  }
  return false ;
}

// Attente après un cycle : BP1/'M' = mode manuel, BP2/'S' = nouveau mélange,
// 'R' = rappel visuel de la position finie, 'L' = boucle auto ON/OFF,
// 'P' = pas-à-pas ON/OFF (actif à la prochaine résolution).
// Si la boucle auto est active : compte à rebours de 3 s puis nouveau cycle.
void attenteFinCycle()
{
  if(autoReplay)
  {
    if(!compteReboursAuto()) return ;          // 3 s écoulées -> nouveau cycle
  }
  while(mode == MODE_SOLVER)
  {
    if(digitalRead(B_BP1)==LOW && boutonStable(B_BP1)) { mode = MODE_MANUEL ; return ; }
    if(digitalRead(B_BP2)==LOW && boutonStable(B_BP2)) return ;
    uint8_t c = lireCommande() ;
    if(c == CMD_MODE)    { mode = MODE_MANUEL ; return ; }
    if(c == CMD_MELANGE) return ;
    if(c == CMD_FINI)    { init_cube_fini() ; affiche() ; }
    if(c == CMD_AUTO)    { autoReplay = !autoReplay ; Serial.printf("Boucle auto %s\n", autoReplay ? "ON" : "OFF") ; }
    if(c == CMD_PASAPAS) { pasAPas = !pasAPas ; Serial.printf("Pas-a-pas %s (actif a la prochaine resolution)\n", pasAPas ? "ON" : "OFF") ; }
    delay(10) ;
  }
}

// ---------------------------------------------------------------------------
// MODE PAS-À-PAS ('P') : la solution se joue coup par coup.
// '+' = avancer d'un coup, '-' = reculer d'un coup.
// Sortie : BP1/'M' = mode manuel, BP2/'S' = nouveau mélange, 'R' = position finie,
//          'P' = quitter le pas-à-pas (la fin de la solution se joue toute seule).
// ---------------------------------------------------------------------------
void bouclePasAPas()
{
  int k = 0 ;                                  // nombre de coups déjà joués
  Serial.printf("\n--- MODE PAS-A-PAS (%d coups) ---\n", histLen) ;
  Serial.printf("'+' = avancer d'un coup, '-' = reculer d'un coup, 'P' = finir tout seul,\n") ;
  Serial.printf("'L' = boucle auto, 'M' = mode manuel, 'S' = nouveau melange, 'R' = position finie\n") ;
  while(true)
  {
    uint8_t c = lireCommande() ;
    if(digitalRead(B_BP1)==LOW && boutonStable(B_BP1)) c = CMD_MODE ;
    else if(digitalRead(B_BP2)==LOW && boutonStable(B_BP2)) c = CMD_MELANGE ;

    if(c == CMD_MODE)    { mode = MODE_MANUEL ; return ; }
    if(c == CMD_MELANGE) return ;
    if(c == CMD_FINI)    { demandeFini = true ; return ; }
    if(c == CMD_AUTO)    { autoReplay = !autoReplay ; Serial.printf("Boucle auto %s\n", autoReplay ? "ON" : "OFF") ; }
    else if(c == CMD_PASAPAS)
    {
      pasAPas = false ;
      Serial.printf("Pas-a-pas OFF : fin de la solution automatique...\n") ;
      break ;
    }
    else if(c == CMD_AVANCE)
    {
      if(k >= histLen)
      {
        Serial.printf("Deja resolu ('-' pour reculer)\n") ;
      }
      else
      {
        int f = hist[k] / 4, q = hist[k] % 4 ;
        Serial.printf("Coup %d/%d : %c%s\n", k+1, histLen, LETTRE[f], q==1?"":(q==2?"2":"'")) ;
        if(!animerMouvement(f, q, TEMPO_MS)) return ;
        k++ ;
        if(k == histLen)
        {
          init_cube_fini() ; affiche() ;
          Serial.printf("### Cube RESOLU ! ###\n") ;
          jouerMusiqueFin() ;
          if(autoReplay && !compteReboursAuto()) return ;
        }
      }
    }
    else if(c == CMD_RECULE)
    {
      if(k == 0)
      {
        Serial.printf("Deja au debut\n") ;
      }
      else
      {
        k-- ;
        int f = hist[k] / 4, q = hist[k] % 4 ;
        int qi = (q == 1) ? 3 : ((q == 2) ? 2 : 1) ;       // quarts inversés
        Serial.printf("Recul du coup %d : %c%s\n", k+1, LETTRE[f], qi==1?"":(qi==2?"2":"'")) ;
        if(!animerMouvement(f, qi, TEMPO_MS)) return ;
      }
    }
    delay(10) ;
  }
  // 'P' a désactivé le pas-à-pas : on termine la solution automatiquement
  for(int i=k; i<histLen; i++)
    if(!animerMouvement(hist[i]/4, hist[i]%4, TEMPO_MS)) return ;
  init_cube_fini() ; affiche() ;
  Serial.printf("### Cube RESOLU ! ###\n") ;
  jouerMusiqueFin() ;
  attenteFinCycle() ;
}

// Remise du cube en position finie ('R') puis attente d'une nouvelle commande
void remiseFini()
{
  resetCube() ;
  init_cube_fini() ;
  affiche() ;
  Serial.printf("Cube remis en position finie.\n") ;
  attenteFinCycle() ;
}

// déroulement des étapes mode solver
void cycleSolver()
{
  Serial.printf("\n########## MODE SOLVER ##########\n") ;
  resetCube() ;
  init_cube_fini() ;
  affiche() ;
  delay(600) ;

  // ----- mélange visible -----
  Serial.printf("--- Melange (%d mouvements) ---\n", NB_MELANGE) ;
  int dernier = -1 ;
  for(int I=0; I<NB_MELANGE; I++)
  {
    int f ;
    do { f = alea(6) ; } while(f == dernier) ;
    dernier = f ;
    int q = 1 + alea(3) ;
    moveFace(f, q) ;
    Serial.printf("%c%s ", LETTRE[f], q == 1 ? "" : (q == 2 ? "2" : "'")) ;
    if(!animerMouvement(f, q, TEMPO_MELANGE)) return ; // BP1 -> mode manuel
  }
  Serial.printf("\n") ;
  afficherCube() ;
    uint8_t p = pauseSurveillee(1500) ;
  if(p == PAUSE_MANUEL)  { mode = MODE_MANUEL ; return ; }
  if(p == PAUSE_MELANGE) return ;                       // 'S' : nouveau mélange
  if(p == PAUSE_FINI)    { demandeFini = true ; return ; }

  // ----- résolution (calcul dans le modèle, affichage série par étape) -----
  Serial.printf("\n--- Resolution (methode couche par couche) ---\n") ;
  histLen = 0 ;                                // l'historique ne gardera que la solution
  void (*etapes[7])() = { croixBlanche, coinsBlancs, etageMilieu, croixJaune,
                          permuterAretesJaunes, permuterCoinsJaunes, orienterCoinsJaunes } ;
  for(int E=0; E<7; E++)
  {
    int debut = histLen ;
    etapes[E]() ;
    Serial.printf("--- %s ---\nCoups : ", NOMS_ETAPES[E]) ;
    afficherHistorique(debut) ;
  }
  if(!cubeResolu()) Serial.printf("!!! ECHEC DU SOLVEUR !!!\n") ;
  else              Serial.printf("Cube resolu en %d coups. Animation sur les LEDs...\n", histLen) ;

  // ----- rejeu de la solution sur les LEDs -----
  if(pasAPas) { bouclePasAPas() ; return ; }   // pas-à-pas : coup par coup

  for(int I=0; I<histLen; I++)
  {
    int f = hist[I] / 4 ;
    int q = hist[I] % 4 ;
   if(!animerMouvement(f, q, TEMPO_MS)) return ; // BP1 -> mode manuel
  }
  init_cube_fini() ;
  affiche() ;
  Serial.printf("### Cube RESOLU ! ###\n") ;
  jouerMusiqueFin() ;              // selon le menu son (aléatoire ou morceau choisi)
  Serial.printf("BP1 = mode manuel, BP2 = nouveau melange\n") ;
  Serial.printf("Telecommande : M mode, R fini, S melange, L auto, P pas-a-pas, +/- coups\n") ;

  // ----- attente : BP1 = manuel, BP2 = nouveau cycle solver -----
  attenteFinCycle() ;
}

void modeManuel()
{
  Serial.printf("\n########## MODE MANUEL ##########\n") ;
  Serial.printf("Tournez une face (capteurs magnetiques). BP2 = retour au mode solver.\n") ;
  while(mode == MODE_MANUEL)
  {
     uint8_t c = lireCommande() ;
    if(c == CMD_MODE || c == CMD_MELANGE) { mode = MODE_SOLVER ; break ; }  // 'M' ou 'S'
    if(c == CMD_FINI)
    {
      resetCube() ;
      init_cube_fini() ;
      affiche() ;
      Serial.printf("Cube remis en position finie.\n") ;
    }
    uint8_t DR = detec_rot() ;
    if(DR == CODE_SWITCH) break ;              // BP2 -> mode solver
    if(DR > 0)
    {
      uint8_t sens = DR % 10 ;
      uint8_t face = DR / 10 ;
      rot(face, sens) ;
      affiche() ;
      clack() ;
      Serial.printf("Face %d, sens %d\n", face + 1, sens) ;
    }
    else
    {
      delay(10) ;
    }
  }
}

//---------------------------------------------------------------------------------------------------------------------------
// prog principal
//---------------------------------------------------------------------------------------------------------------------------

void setup()
{
   Serial.begin(115200) ;
   delay(1000) ;
   Serial.println("init cube");
   for(int I=0; I<NB_FACE; I++)
  {
   pinMode(B1_FACE[I],INPUT) ;
   pinMode(B2_FACE[I],INPUT) ;
  }
  pinMode(B_BP1,INPUT_PULLUP) ;
  pinMode(B_BP2,INPUT_PULLUP) ;
  pinMode(B_BUZ,OUTPUT) ;
  digitalWrite(B_BUZ,LOW) ;
  
  #ifdef ARDUINO
    initEspNow() ;                             // réception des commandes ESP-NOW
  #endif
  delay(100) ;
  init_all_aff() ;

   init_cube_fini();
   affiche() ;

   Serial.printf("\n=== Rubik's cube LED : demarrage en MODE SOLVER ===\n") ;
   Serial.printf("BP1 (broche %d) = mode manuel, BP2 (broche %d) = mode solver, buzzer broche %d\n",
                 B_BP1, B_BP2, B_BUZ) ;
   Serial.printf("Telecommande : M mode, R fini, S melange, L boucle auto, P pas-a-pas, +/- coups\n") ;
}

void loop()
{
  if(mode == MODE_SOLVER)
  {
    cycleSolver() ;
    if(demandeFini)                          // commande 'R' pendant une animation
    {
      demandeFini = false ;
      remiseFini() ;
    }
  }
  else
  {
    modeManuel() ;
  }
}

#ifndef ARDUINO
// ===========================================================================
// TESTS SUR PC (g++ -x c++ rubiks_cube_leds_2modes.ino && ./a.out)
// Vérifie : santé du solveur, cohérence des musiques, pas-à-pas
// (avancer/reculer), compte à rebours de la boucle auto.
// ===========================================================================
#include <cassert>

// Applique au cube LED un mouvement solveur (f,q), comme animerMouvement
// mais sans pause ni clack (référence pour les comparaisons d'état).
static void appliquerAuCubeLED(uint8_t f, uint8_t q)
{
  uint8_t fc   = FACE_SOLVER_VERS_CUBE[f] ;
  uint8_t sens = (q == 3) ? 2 : 1 ;
  uint8_t nb   = (q == 2) ? 2 : 1 ;
  for(uint8_t i=0; i<nb; i++) rot(fc, sens) ;
}

static bool cubeLEDIdentique(const uint32_t ref[NB_FACE][NB_CASE])
{
  for(int f=0; f<NB_FACE; f++)
    for(int i=0; i<NB_CASE; i++)
      if(CUBE[f][i] != ref[f][i]) return false ;
  return true ;
}

int main()
{
  srand(12345) ;
  init_cube_fini() ;

  // ----- (e) cohérence des 7 musiques (déjà vérifié par static_assert) -----
  Serial.printf("Musiques : 7 melodies coherentes (notes/durees)\n") ;

  // ----- (a) santé du solveur : 300 mélanges résolus -----
  int echecs = 0 ; double total = 0 ; int maxi = 0 ;
  for(int t=0; t<300; t++)
  {
    resetCube() ;
    melanger(25) ;
    resoudre() ;
    total += histLen ;
    if(histLen > maxi) maxi = histLen ;
    if(!cubeResolu()) echecs++ ;
  }
  Serial.printf("Solveur : 300 melanges, %d echecs, moyenne %.1f coups, max %d\n",
                echecs, total/300.0, maxi) ;
  assert(echecs == 0) ;

  // ----- (b)+(c) pas-à-pas : avancer, reculer, re-avancer -----
  mode = MODE_SOLVER ; pasAPas = true ; autoReplay = false ;
  resetCube() ; init_cube_fini() ;
  melanger(25) ;                               // le modèle mémorise le mélange dans hist
  static uint32_t apresMelange[NB_FACE][NB_CASE] ;
  for(int i=0; i<histLen; i++) appliquerAuCubeLED(hist[i]/4, hist[i]%4) ;
  memcpy(apresMelange, CUBE, sizeof(CUBE)) ;   // état LED après mélange
  resoudre() ;                                 // hist = solution uniquement
  assert(cubeResolu()) ;
  int n = histLen ;
  Serial.printf("Pas-a-pas : solution de %d coups\n", n) ;
  assert(n + 3 < 1024) ;

  // séquence : '-' au début, avancer n-1 coups, reculer n-1 coups, re-avancer, sortir
  videCmd() ;
  pousseCmd('-') ;                             // "Deja au debut"
  for(int i=0; i<n-1; i++) pousseCmd('+') ;
  for(int i=0; i<n-1; i++) pousseCmd('-') ;
  for(int i=0; i<n-1; i++) pousseCmd('+') ;
  pousseCmd('M') ;
  bouclePasAPas() ;
  assert(mode == MODE_MANUEL) ;

  // le cube LED doit être : état post-mélange + (n-1) premiers coups de la solution
  static uint32_t obtenu[NB_FACE][NB_CASE] ;
  memcpy(obtenu, CUBE, sizeof(CUBE)) ;
  memcpy(CUBE, apresMelange, sizeof(CUBE)) ;
  for(int i=0; i<n-1; i++) appliquerAuCubeLED(hist[i]/4, hist[i]%4) ;
  assert(cubeLEDIdentique(obtenu)) ;
  Serial.printf("Pas-a-pas : avance/recul OK (cube LED conforme a la reference)\n") ;

  // ----- (d1) boucle auto : compte à rebours de 3 s puis nouveau cycle -----
  videCmd() ; pasAPas = false ; mode = MODE_SOLVER ; autoReplay = true ;
  unsigned long t0 = millis() ;
  attenteFinCycle() ;
  unsigned long dt = millis() - t0 ;
  Serial.printf("Boucle auto : attente de %lu ms (attendu ~3000)\n", dt) ;
  assert(dt >= 2900 && dt < 5000) ;

  // ----- (d2) 'L' pendant le compte à rebours -> annulation, 'M' -> manuel -----
  videCmd() ; pousseCmd('L') ; pousseCmd('M') ;
  autoReplay = true ; mode = MODE_SOLVER ;
  t0 = millis() ;
  attenteFinCycle() ;
  dt = millis() - t0 ;
  assert(mode == MODE_MANUEL) ;
  assert(!autoReplay) ;
  assert(dt < 2500) ;
  Serial.printf("Boucle auto : annulation par 'L' OK (%lu ms)\n", dt) ;

  Serial.printf("\n=== TOUS LES TESTS SONT PASSES ===\n") ;
  return 0 ;
}
#endif
