/* snopt7_c API for pagmo_plugins_nonfree on SNOPT 7.5 (MIGRATION.md M5).
 *
 * ppnf's SNOPT 7.2-7.6 path dlopens a library exporting snInit, setIntParameter, setRealParameter,
 * solveA and deleteSNOPT on the snProblem_76 layout (the later snopt-interface C API). SNOPT 7.5's own
 * C interface has a different snProblem and no solveA, so these five functions are implemented here
 * on the C-bound kernels SNOPT 7.5 ships in interfaces/src/snopt_wrapper.f90.
 *
 * Built by scripts/build_snopt.sh into the SNOPT prefix (outside this repo), linked with SNOPT's
 * snopt_wrapper.o and libsnopt7. Contains no SNOPT code. BSD-3-Clause, like in_grasp_py.
 */
#include <stdlib.h>
#include <string.h>

#include <pagmo_plugins_nonfree/bogus_libs/snopt7_c_lib/snopt7_c.h>

/* SNOPT 7.5, interfaces/src/snopt_wrapper.f90 (bind(C) routines; scalars by value). */
void f_sninit(const char *name, int len, int iPrint, int iSumm, int *iw, int leniw, double *rw, int lenrw);
void f_snseti(const char *option, int len, int ivalue, int *errors, int *iw, int leniw, double *rw, int lenrw);
void f_snsetr(const char *option, int len, double rvalue, int *errors, int *iw, int leniw, double *rw,
              int lenrw);
void f_snmema(int *inform, int nF, int n, int lenA, int lenG, int *miniw, int *minrw, int *iw, int leniw,
              double *rw, int lenrw);
void f_snkera(int start, const char *name, int nF, int n, double ObjAdd, int ObjRow, snFunA usrfun,
              isnLog_76 snLog, isnLog2_76 snLog2, isqLog_76 sqLog, isnSTOP_76 snSTOP, int *iAfun, int *jAvar,
              int neA, double *A, int *iGfun, int *jGvar, int neG, double *xlow, double *xupp, double *Flow,
              double *Fupp, double *x, int *xstate, double *xmul, double *F, int *Fstate, double *Fmul,
              int *info, int *nS, int *nInf, double *sInf, int *miniw, int *minrw, int *iu, int leniu,
              double *ru, int lenru, int *iw, int leniw, double *rw, int lenrw);
void f_snend(int iPrint);

enum { kPrintUnit = 9, kSummaryUnit = 6, kInitialWorkspace = 500 };

static int set_int(snProblem_76 *prob, const char *option, int value)
{
    int errors = 0;
    f_snseti(option, (int)strlen(option), value, &errors, prob->iw, prob->leniw, prob->rw, prob->lenrw);
    return errors;
}

static void zero(snProblem_76 *prob)
{
    memset(prob, 0, sizeof(*prob));
}

__PAGMO_VISIBLE void snInit(snProblem_76 *prob, char *name, char *prtfile, int summOn)
{
    zero(prob);
    prob->name = name;
    prob->leniw = kInitialWorkspace;
    prob->lenrw = kInitialWorkspace;
    prob->iw = malloc(sizeof(int) * (size_t)prob->leniw);
    prob->rw = malloc(sizeof(double) * (size_t)prob->lenrw);
    /* An empty prtfile means no print file (f_sninit then ignores the unit). */
    f_sninit(prtfile, (int)strlen(prtfile), kPrintUnit, summOn ? kSummaryUnit : 0, prob->iw, prob->leniw,
             prob->rw, prob->lenrw);
    prob->initCalled = 1;
}

__PAGMO_VISIBLE int setIntParameter(snProblem_76 *prob, char stropt[], int opt)
{
    return set_int(prob, stropt, opt);
}

__PAGMO_VISIBLE int setRealParameter(snProblem_76 *prob, char stropt[], double opt)
{
    int errors = 0;
    f_snsetr(stropt, (int)strlen(stropt), opt, &errors, prob->iw, prob->leniw, prob->rw, prob->lenrw);
    return errors;
}

/* SNOPTA with C (0-based) indices and objective row; the kernel wants 1-based ones. */
__PAGMO_VISIBLE int solveA(snProblem_76 *prob, int start, int nF, int n, double ObjAdd, int ObjRow, snFunA usrfun,
                           int neA, int *iAfun, int *jAvar, double *A, int neG, int *iGfun, int *jGvar,
                           double *xlow, double *xupp, double *Flow, double *Fupp, double *x, int *xstate,
                           double *xmul, double *F, int *Fstate, double *Fmul, int *nS, int *nInf, double *sInf)
{
    int i, info = 0, miniw = 0, minrw = 0;
    if (prob->initCalled != 1)
        return -1;

    /* Grow the workspace to SNOPT's estimate; realloc keeps the options already stored in it. */
    f_snmema(&info, nF, n, neA, neG, &miniw, &minrw, prob->iw, prob->leniw, prob->rw, prob->lenrw);
    if (miniw > prob->leniw) {
        prob->leniw = miniw;
        prob->iw = realloc(prob->iw, sizeof(int) * (size_t)prob->leniw);
        set_int(prob, "Total int workspace", prob->leniw);
    }
    if (minrw > prob->lenrw) {
        prob->lenrw = minrw;
        prob->rw = realloc(prob->rw, sizeof(double) * (size_t)prob->lenrw);
        set_int(prob, "Total real workspace", prob->lenrw);
    }
    prob->memCalled = 1;

    for (i = 0; i < neA; ++i) {
        ++iAfun[i];
        ++jAvar[i];
    }
    for (i = 0; i < neG; ++i) {
        ++iGfun[i];
        ++jGvar[i];
    }
    f_snkera(start, prob->name ? prob->name : "", nF, n, ObjAdd, ObjRow + 1, usrfun, prob->snLog, prob->snLog2,
             prob->sqLog, prob->snSTOP, iAfun, jAvar, neA, A, iGfun, jGvar, neG, xlow, xupp, Flow, Fupp, x,
             xstate, xmul, F, Fstate, Fmul, &info, nS, nInf, sInf, &miniw, &minrw, prob->iu, prob->leniu,
             prob->ru, prob->lenru, prob->iw, prob->leniw, prob->rw, prob->lenrw);
    for (i = 0; i < neA; ++i) {
        --iAfun[i];
        --jAvar[i];
    }
    for (i = 0; i < neG; ++i) {
        --iGfun[i];
        --jGvar[i];
    }
    return info;
}

__PAGMO_VISIBLE void deleteSNOPT(snProblem_76 *prob)
{
    f_snend(kPrintUnit); /* closing a unit that was never opened is a no-op */
    free(prob->iw);
    free(prob->rw);
    zero(prob); /* iu / ru belong to the caller */
}
