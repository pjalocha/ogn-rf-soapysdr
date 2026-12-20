/*
    Declarations for Takuya Ooura's General Purpose FFT Package.

    The descriptive comment below is taken from Ooura's "fftsg.c":

        https://www.kurims.kyoto-u.ac.jp/~ooura/fft.html
        Copyright Takuya OOURA, 1996-2001. Use, copying, modification and
        distribution are permitted for any purpose and without fee, and
        Ooura asks that the package be named when the code is modified.

    The declarations themselves are part of the OGN project and are
    distributed under the GNU General Public License, version 3 or later;
    see the file "LICENSE".
*/

/*
Fast Fourier/Cosine/Sine Transform
    dimension   :one
    data length :power of 2
    decimation  :frequency
    radix       :split-radix
    data        :inplace
    table       :use
functions
    cdft: Complex Discrete Fourier Transform
    rdft: Real Discrete Fourier Transform
    ddct: Discrete Cosine Transform
    ddst: Discrete Sine Transform
    dfct: Cosine Transform of RDFT (Real Symmetric DFT)
    dfst: Sine Transform of RDFT (Real Anti-symmetric DFT)
*/
// function prototypes
    void cdft(int, int, float *, int *, float *);
    void rdft(int, int, float *, int *, float *);
    void ddct(int, int, float *, int *, float *);
    void ddst(int, int, float *, int *, float *);
    void dfct(int, float *, float *, int *, float *);
    void dfst(int, float *, float *, int *, float *);

    void cdft(int, int, double *, int *, double *);
    void rdft(int, int, double *, int *, double *);
    void ddct(int, int, double *, int *, double *);
    void ddst(int, int, double *, int *, double *);
    void dfct(int, double *, double *, int *, double *);
    void dfst(int, double *, double *, int *, double *);

