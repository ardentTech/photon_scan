#include "easing.h"
#include <math.h>


double cubic(const double x) {
    return pow(x, 2.0) * (3 - 2 * x);
}

double linear(const double x) {
    return x;
}

double quadratic_ease_in(const double x) {
    return pow(x, 2.0);
}

double quadratic_ease_out(const double x) {
    return 1.0 - pow(1.0 - x, 2.0);
}