// Test PC de la règle « trames de 2,5 ms » (../c5mk_ident/sigid_rhythm.h).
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
int main(void){
  int fails=0;
  /* relevé : écarts en multiples de 2,5 ms (50 points) */
  const int gaps[]={150,200,150,200,250,150,200,300,150};
  floor_(); int t=20; for(int i=0;i<9;i++){ burst(t,5); t+=gaps[i]; }
  rhythm_t r=rhythm_measure(env,N,DT);
  int ok=sig_classify(&r,-55,0,600,0)==SIG_DJI; fails+=!ok;
  printf("%s DJI en trames clairsemées (framed=%d duty=%u corr=%u)\n",ok?"ok   ":"ECHEC",r.framed,r.duty_pct,r.corr_pct);
  /* salves au hasard (Wi-Fi) : combien passent pour du DJI ? */
  int bad=0; const int trials=3000;
  for(int k=0;k<trials;k++){ floor_(); int n=4+rand()%40; for(int i=0;i<n;i++) burst(rand()%N,1+rand()%12);
    r=rhythm_measure(env,N,DT); bad+=sig_classify(&r,-55,0,600,0)==SIG_DJI; }
  ok=bad*200<trials; fails+=!ok;
  printf("%s salves au hasard prises pour du DJI : %d sur %d\n",ok?"ok   ":"ECHEC",bad,trials);
  return fails!=0;
}
