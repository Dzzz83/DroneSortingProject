/* Exact bounded voxel traversal for the opt-in study mapper. No cone filling. */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

static PyObject *free_mask(PyObject *self, PyObject *args)
{
    PyObject *points, *start_object, *bounds_object;
    PyObject *start = NULL, *bounds = NULL, *mask = NULL;
    Py_buffer buffer = {0};
    double resolution, origin[3];
    long long lower[3], upper[3], shape[3], initial[3];
    Py_ssize_t cells = 1;
    (void)self;
    if (!PyArg_ParseTuple(args, "OOdO", &points, &start_object, &resolution, &bounds_object))
        return NULL;
    if (!isfinite(resolution) || resolution <= 0) {
        PyErr_SetString(PyExc_ValueError, "Resolution must be finite and positive");
        return NULL;
    }
    start = PySequence_Fast(start_object, "Expected three origin coordinates");
    bounds = PySequence_Fast(bounds_object, "Expected six inclusive voxel bounds");
    if (!start || !bounds) goto fail;
    if (PySequence_Fast_GET_SIZE(start) != 3 || PySequence_Fast_GET_SIZE(bounds) != 6) {
        PyErr_SetString(PyExc_ValueError, "Origin/bounds dimensions disagree");
        goto fail;
    }
    for (int axis = 0; axis < 3; ++axis) {
        origin[axis] = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(start, axis));
        lower[axis] = PyLong_AsLongLong(PySequence_Fast_GET_ITEM(bounds, 2*axis));
        upper[axis] = PyLong_AsLongLong(PySequence_Fast_GET_ITEM(bounds, 2*axis+1));
        if (PyErr_Occurred()) goto fail;
        /* Bound integer conversion/subtraction before using indices. Physical
           warehouse coordinates are far inside this exactly represented range. */
        double coordinate = floor(origin[axis]/resolution);
        if (!isfinite(coordinate) || fabs(coordinate) > 9e15 ||
            lower[axis] < -9000000000000000LL || upper[axis] > 9000000000000000LL ||
            upper[axis] < lower[axis]) {
            PyErr_SetString(PyExc_ValueError, "Invalid voxel coordinates/bounds");
            goto fail;
        }
        initial[axis] = (long long)coordinate;
        if (initial[axis] < lower[axis] || initial[axis] > upper[axis] ||
            !isfinite(lower[axis]*resolution) || !isfinite((upper[axis]+1)*resolution)) {
            PyErr_SetString(PyExc_ValueError, "Origin must be inside finite voxel window");
            goto fail;
        }
        shape[axis] = upper[axis]-lower[axis]+1;
        if (shape[axis] > PY_SSIZE_T_MAX/cells) {
            PyErr_SetString(PyExc_OverflowError, "Voxel mask exceeds addressable size");
            goto fail;
        }
        cells *= (Py_ssize_t)shape[axis];
    }
    if (PyObject_GetBuffer(points, &buffer, PyBUF_FORMAT | PyBUF_STRIDES) < 0) goto fail;
    if (buffer.ndim != 2 || buffer.shape[1] != 3 || buffer.itemsize != sizeof(double) ||
        !buffer.format || strcmp(buffer.format, "d") || !PyBuffer_IsContiguous(&buffer, 'C') ||
        (uintptr_t)buffer.buf % sizeof(double) || buffer.shape[0] < 0 ||
        buffer.shape[0] > PY_SSIZE_T_MAX/(3*(Py_ssize_t)sizeof(double)) ||
        buffer.len != buffer.shape[0]*3*(Py_ssize_t)sizeof(double)) {
        PyErr_SetString(PyExc_ValueError, "Expected contiguous native float64 Nx3 endpoints");
        goto fail;
    }
    const double *endpoints = (const double *)buffer.buf;
    for (Py_ssize_t i = 0; i < buffer.shape[0]*3; ++i) {
        if (!isfinite(endpoints[i]) || !isfinite(endpoints[i]-origin[i%3]) || fabs(endpoints[i]/resolution) > 9e15) {
            PyErr_SetString(PyExc_ValueError, "Invalid endpoint coordinate");
            goto fail;
        }
    }
    mask = PyByteArray_FromStringAndSize(NULL, cells);
    if (!mask) goto fail;
    unsigned char *visited = (unsigned char *)PyByteArray_AS_STRING(mask);
    memset(visited, 0, (size_t)cells);
    Py_BEGIN_ALLOW_THREADS
    for (Py_ssize_t ray = 0; ray < buffer.shape[0]; ++ray) {
        long long current[3], final[3];
        int step[3];
        double crossing[3], increment[3], window_exit = INFINITY;
        for (int axis = 0; axis < 3; ++axis) {
            double endpoint = endpoints[3*ray+axis];
            double direction = endpoint-origin[axis];
            current[axis] = initial[axis];
            final[axis] = (long long)floor(endpoint/resolution);
            step[axis] = (direction > 0)-(direction < 0);
            crossing[axis] = step[axis] ? ((current[axis]+(step[axis] > 0))*resolution-origin[axis])/direction : INFINITY;
            increment[axis] = step[axis] ? resolution/fabs(direction) : INFINITY;
            if (step[axis]) {
                double boundary = step[axis] > 0 ? (upper[axis]+1)*resolution : lower[axis]*resolution;
                double exit = (boundary-origin[axis])/direction;
                if (exit < window_exit) window_exit = exit;
            }
        }
        /* A straight ray crosses at most the sum of window extents. Zero-time
           start faces and endpoint faces follow the NumPy reference exactly. */
        long long budget = shape[0]+shape[1]+shape[2]+1;
        for (long long iteration = 0; iteration < budget; ++iteration) {
            double exit = fmin(fmin(crossing[0], crossing[1]), crossing[2]);
            int inside = current[0] >= lower[0] && current[0] <= upper[0] &&
                         current[1] >= lower[1] && current[1] <= upper[1] &&
                         current[2] >= lower[2] && current[2] <= upper[2];
            if (inside && exit > 0) {
                Py_ssize_t index = (Py_ssize_t)(((current[0]-lower[0])*shape[1]+current[1]-lower[1])*shape[2]+current[2]-lower[2]);
                visited[index] = 1;
            }
            if ((current[0] == final[0] && current[1] == final[1] && current[2] == final[2]) ||
                !(exit < 1 && exit < window_exit)) break;
            for (int axis = 0; axis < 3; ++axis) {
                if (fabs(crossing[axis]-exit) < 1e-12) {
                    current[axis] += step[axis];
                    crossing[axis] += increment[axis];
                }
            }
        }
    }
    Py_END_ALLOW_THREADS
    PyBuffer_Release(&buffer);
    Py_DECREF(start);
    Py_DECREF(bounds);
    return mask;
fail:
    if (buffer.obj) PyBuffer_Release(&buffer);
    Py_XDECREF(start);
    Py_XDECREF(bounds);
    Py_XDECREF(mask);
    return NULL;
}

static PyMethodDef methods[] = {
    {"free_mask", free_mask, METH_VARARGS, "Exact DDA union as an XYZ byte mask; endpoints are float64 Nx3."},
    {NULL, NULL, 0, NULL}
};
static struct PyModuleDef module = {PyModuleDef_HEAD_INIT, "_drone_sorting_raytrace", NULL, -1, methods,
                                   NULL, NULL, NULL, NULL};
PyMODINIT_FUNC PyInit__drone_sorting_raytrace(void) { return PyModule_Create(&module); }
