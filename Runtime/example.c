#include "nskin_runtime.h"
#include <stdlib.h>
#include <stdio.h>

int main(int argc,char **argv) {
    if (argc!=2) return 2;
    FILE *f=fopen(argv[1],"rb");
    if (!f || fseek(f,0,SEEK_END)) return 2;
    long n=ftell(f); rewind(f);
    if (n<=0) return 2;
    void *data=malloc((size_t)n);
    if (!data || fread(data,1,(size_t)n,f)!=(size_t)n) return 2;
    fclose(f);
    nskin_model m;
    if (!nskin_open(&m,data,(size_t)n)) { free(data); return 1; }
    float coeff[48];
    float *xyz=(float *)malloc(3*m.count*sizeof(float));
    nskin_state state={0};
    int ok=nskin_motion_weights(&m,1.5f,&state,coeff) && nskin_apply(&m,1.5f,coeff,xyz);
    if (ok) printf("%u vertices, first vertex %.5f %.5f %.5f\n",m.count,xyz[0],xyz[1],xyz[2]);
    free(xyz); free(data);
    return ok ? 0:1;
}
