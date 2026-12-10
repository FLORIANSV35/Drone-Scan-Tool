// Test PC des règles DJI : trames de 2,5 ms (O4) et période de 10 ms (O3) (../c5mk_ident/sigid_rhythm.h).
//   cc -std=c11 -Wall -I firmware/c5mk_ident firmware/tests/c5mk_framed_test.c -o /tmp/framedtest && /tmp/framedtest
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sigid_rhythm.h"
#define N 1600
#define DT 50000
static uint8_t env[N];
static void floor_(void){ for(int i=0;i<N;i++) env[i]=rand()%3; }
static void burst(int at,int len){ for(int i=at;i<at+len && i<N;i++) env[i]=180+rand()%40; }
/* Relevés réels (2026-12-10) : DJI O3 Air Unit, 40 MHz CH2. Temps en µs d'un début de salve au suivant, 0 = fin. */
static const int o3[][41]={
  {6200,3800,6200,3800,6200,3800,10000,650,9350,850,9150,6250,400,3350,6200},
  {3750,6250,3750,800,5450,3750,300,5950,3750,6250,100,3650,950,5300,3750,800,9200,600,9400},
  {700,5650,200,150,3300,300,500,5450,400,3350,450,250,5550,3750,6250,3750,6250,3750,850,5400,3750,600,5750,3650,1000,5250},
  {3750,6250,3750,6250,3750,200,6050,3750,100,750,5400,3750,10000,600,9400,10000},
  {450,5850,200,100,3400,600,5600,3800,750,5450,3800,550,5650,300,3500,1000,5250,3750,650,5550,3800,800,5400,3800,500},
  {3750,6250,3750,6250,3750,10000,10000,10000,6300,200,200,3300,6250,100,100,250,3300},
  {6200,3800,550,5650,3800,6200,3800,550,5650,300,3500,6200,450,3350,550,9450,10000,150,400},
  {3400,550,5650,100,100,150,3450,300,5900,3800,550,5650,3800,6200,3800,550,5650,3800,350,150,250,5450,3800,600,5600,3800,200},
  {10000,550,5650,250,150,3400,6350,250,3400,550,5650,3800,6200,3800,500,5700,3800,1000,5200,3800},
  {6200,3800,550,9450,10000,650,9350,200,6050,300,3450,550,5700,150,3600,600,5600,3800,550,5650},
  {700,9300,6300,200,200,3300,950,5400,300,3350,6250,3750,900,5350,3750,850,5400,3750,6250,3750,200},
  {3800,10000,400,250,9350,10000,6250,3750,6300,350,3350,950,5250,3800,6200,3800},
  {6200,3800,6200,3800,6200,3800,10000,10000,400,9600,6200,250,3550,400,6200},
  {3800,6200,3800,10000,800,5400,350,3450,600,250,5350,3800,6300,150,150,3400,650,9350,6200,3800},
  {6250,100,250,3400,10000,6200,3800,6200,3800,10000,6200,400,3400,800,5400,3800,600,5700,250},
  {3800,10000,6200,3800,6200,3800,10000,700,5500,3800,6200,3800,10000},
  {10000,850,9150,6200,3800,10000,6200,150,3650,400,5800,3800,650,9350,6200},
  {3800,10000,6200,3800,10000,700,9300,6200,3800,10000,6200,250,3550},
  {10000,6200,3800,6200,3800,750,9250,100,6100,3800,500,9500,10000,1000,5200},
  {6200,3800,6200,3800,150,9850,100,6100,3800,6200,3800,10000,100,6100,3800},
  {100,200,3450,10000,6250,3750,10000,1000,250,450,8300,6250,3750,1250,100,350,8300,6250,3750},
  {10000,6200,3800,6250,300,3450,600,9400,6200,3800,10000,10000,6200},
  {6200,3800,600,5600,3800,10000,600,5600,3800,6200,200,200,3400,10000,800,5400,3800},
  {300,9700,250,5950,3800,850,9150,6200,3800,100,6100,3800,200,9800,900,5300,3800,6300},
  {5300,4700,1200,400,8400,400,400,9200,650,550,400,4800,100,100,3400,350,300,5550,3800,500,5700,3800,6200,3800,200,200,100,200}
};
/* L'enveloppe reconstruite à partir d'un relevé (salves d'environ 650 µs, moins si la suivante arrive avant). */
static void replay(const int *g){ floor_(); int t=20;
  for(int i=0;i<=40;i++){ int next=i<40?g[i]/50:0; int len=9+rand()%6; if(next && next<=len) len=next>1?next-1:1; burst(t,len); if(!next) break; t+=next; } }
int main(void){
  int fails=0;
  /* relevé : écarts en multiples de 2,5 ms (50 points) */
  const int gaps[]={150,200,150,200,250,150,200,300,150};
  floor_(); int t=20; for(int i=0;i<9;i++){ burst(t,5); t+=gaps[i]; }
  rhythm_t r=rhythm_measure(env,N,DT);
  int ok=sig_classify(&r,-55,0,600,0)==SIG_DJI; fails+=!ok;
  printf("%s DJI en trames clairsemées (framed=%d duty=%u corr=%u)\n",ok?"ok   ":"ECHEC",r.framed,r.duty_pct,r.corr_pct);
  const int no3=sizeof o3/sizeof o3[0]; int good=0;
  for(int k=0;k<no3;k++){ replay(o3[k]); r=rhythm_measure(env,N,DT); int d=sig_classify(&r,-36,0,380,0)==SIG_DJI; good+=d;
    if(!d) printf("      relevé %d raté (corr10=%u duty=%u)\n",k,r.corr10_pct,r.duty_pct); }
  ok=good*10>=no3*9; fails+=!ok;
  printf("%s DJI O3 : %d relevés sur %d reconnus\n",ok?"ok   ":"ECHEC",good,no3);
  /* enveloppes brutes enregistrées : le même O3 en train d'envoyer la vidéo, de 5765 à 5825 MHz */
  FILE *f=fopen("firmware/tests/c5mk_o3_env.txt","r");
  int n=0; good=0; int freq; static char hex[2*N+1];
  while(f && fscanf(f,"%d %3200s",&freq,hex)==2){ for(int i=0;i<N;i++){ unsigned v; sscanf(hex+2*i,"%2x",&v); env[i]=v; }
    r=rhythm_measure(env,N,DT); int d=sig_classify(&r,-40,0,125,0)==SIG_DJI; n++; good+=d;
    if(!d) printf("      %d MHz raté (corr10=%u lissé=%u)\n",freq,r.corr10_pct,r.smooth10_pct); }
  if(f) fclose(f);
  ok=n>0 && good*10>=n*9; fails+=!ok;
  printf("%s DJI O3 en pleine vidéo : %d enregistrements sur %d reconnus\n",ok?"ok   ":"ECHEC",good,n);
  /* Wi-Fi chargé : longues salves au hasard, 30 à 70 % du temps */
  int busy=0;
  for(int k=0;k<3000;k++){ floor_(); int at=rand()%60, duty=30+rand()%40, mean=5+rand()%60;
    while(at<N){ int len=1+rand()%(2*mean); burst(at,len); at+=len+1+rand()%(2*mean*(100-duty)/duty+1); }
    r=rhythm_measure(env,N,DT); busy+=sig_classify(&r,-40,0,125,0)==SIG_DJI; }
  ok=busy*50<3000; fails+=!ok;
  printf("%s Wi-Fi chargé pris pour du DJI : %d mesures sur 3000 (il en faut 3 sur 5)\n",ok?"ok   ":"ECHEC",busy);
  /* salves au hasard (Wi-Fi) : combien passent pour du DJI ? */
  int bad=0; const int trials=3000;
  for(int k=0;k<trials;k++){ floor_(); int n=4+rand()%40; for(int i=0;i<n;i++) burst(rand()%N,1+rand()%12);
    r=rhythm_measure(env,N,DT); bad+=sig_classify(&r,-55,0,600,0)==SIG_DJI; }
  ok=bad*200<trials; fails+=!ok;
  printf("%s salves au hasard prises pour du DJI : %d sur %d\n",ok?"ok   ":"ECHEC",bad,trials);
  return fails!=0;
}
