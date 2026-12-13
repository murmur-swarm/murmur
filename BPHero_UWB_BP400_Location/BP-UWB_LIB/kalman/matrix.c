//==============       Matrix Operations       =============//
#include "matrix.h"
#include "stdlib.h"
#include "math.h"
#include "kalman.h"

//============================================================================//
//==                          Matrix Addition                                ==//
//============================================================================//
//== Description: Adds two m*n matrices, stores the result in a third matrix. ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the first matrix                                ==//
//==          *b - pointer to the second matrix                               ==//
//==          *c - pointer to the result matrix                               ==//
//==          m  - number of rows                                             ==//
//==          n  - number of columns                                          ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixAdd(float *a, float *b, float *c, unsigned char m, unsigned char n)
{
  unsigned char i;
  
  // Iterate through each element of the matrices
  for (i = 0; i < m * n; i++)
  {
    // Add corresponding elements and store in result matrix
    c[i] = a[i] + b[i];
  }
}

//============================================================================//
//==                          Matrix Subtraction                             ==//
//============================================================================//
//== Description: Subtracts two m*n matrices, stores the result in a third    ==//
//==              matrix.                                                     ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the first matrix                                ==//
//==          *b - pointer to the second matrix                               ==//
//==          *c - pointer to the result matrix                               ==//
//==          m  - number of rows                                             ==//
//==          n  - number of columns                                          ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixMinus(float *a, float *b, float *c, unsigned char m, unsigned char n)
{
  unsigned char i;
  
  // Iterate through each element of the matrices
  for (i = 0; i < m * n; i++)
  {
    // Subtract corresponding elements and store in result matrix
    c[i] = a[i] - b[i];
  }
}

//============================================================================//
//==                          Matrix Multiplication                          ==//
//============================================================================//
//== Description: Multiplies an m*p matrix with a p*n matrix, stores the      ==//
//==              result in an m*n matrix.                                    ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the first matrix (m*p)                          ==//
//==          *b - pointer to the second matrix (p*n)                         ==//
//==          *c - pointer to the result matrix (m*n)                         ==//
//==          m  - number of rows of the first matrix                         ==//
//==          p  - number of columns of the first matrix and rows of the      ==//
//==               second matrix                                              ==//
//==          n  - number of columns of the second matrix                     ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixMul(float *a, float *b, float *c, unsigned char m, unsigned char p, unsigned char n)
{
  unsigned char i, j, k;
  
  // Iterate through each row of the first matrix
  for (i = 0; i < m; i++)
  {
    // Iterate through each column of the second matrix
    for (j = 0; j < n; j++)
    {
      c[i * n + j] = 0.0;
      // Compute the dot product of the row of the first matrix and the column of the second matrix
      for (k = 0; k < p; k++)
      {
        c[i * n + j] += a[i * p + k] * b[k * n + j];
      }
    }
  }
}

//============================================================================//
//==                            Matrix Transpose                             ==//
//============================================================================//
//== Description: Transposes an m*n matrix, stores the result in an n*m       ==//
//==              matrix.                                                     ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the input matrix                                ==//
//==          *c - pointer to the transposed matrix                           ==//
//==          m  - number of rows of the input matrix                         ==//
//==          n  - number of columns of the input matrix                      ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixTrans(float *a, float *c, unsigned char m, unsigned char n)
{
  unsigned char i, j;
  
  // Iterate through each row and column
  for (i = 0; i < n; i++)
  {
    for (j = 0; j < m; j++)
    {
      // Assign the transpose of the element
      c[i * m + j] = a[j * n + i];
    }
  }
}

//============================================================================//
//==                        Matrix Determinant (2x2)                         ==//
//============================================================================//
//== Description: Calculates the determinant of a 2x2 matrix.                 ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the input matrix                                ==//
//==          m  - number of rows of the input matrix                         ==//
//==          n  - number of columns of the input matrix                      ==//
//== Returns:    - determinant value                                          ==//
//============================================================================//
float MatrixDet1(float *a, unsigned char m, unsigned char n)
{
  signed char i, j, k, p, r;
  float Temp = 1, Temp1 = 1, S = 0, S1 = 0;
  float X;
  
  // Handle 2x2 matrix determinant calculation
  if (n == 2)
  {
    for (i = 0; i < m; i++)
    {
      for (j = 0; j < n; j++)
      {
        // Alternate multiplication for determinant calculation
        if ((i + j) % 2)
        {
          Temp1 *= a[i * n + j];
        }
        else
        {
          Temp *= a[i * n + j];
        }
      }
    }
    X = Temp - Temp1;
  }
  else
  {
    // General case for larger matrices
    for (k = 0; k < n; k++)
    { 
      for (i = 0, j = k; i < m && j < n; i++, j++)
      {
        Temp *= a[i * n + j];
      }
      if (m - i)
      { 
        for (p = m - i, r = m - 1; p > 0; p--, r--)
        {
          Temp *= a[r * n + p - 1];
        }
      }
      S += Temp;
      Temp = 1;
    }
      
    for (k = n - 1; k >= 0; k--)
    { 
      for (i = 0, j = k; i < m && j >= 0; i++, j--)
      {
        Temp1 *= a[i * n + j];
      }
      if (m - i)
      {
        for (p = m - 1, r = i; r < m; p--, r++)
        {
          Temp1 *= a[r * n + p];
        }
      } 
      S1 += Temp1;
      Temp1 = 1;
    }
    X = S - S1;
  }
  
  return X;
}

//============================================================================//
//==                        Matrix Inverse (2x2)                             ==//
//============================================================================//
//== Description: Calculates the inverse of a 2x2 matrix.                    ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the input matrix                                ==//
//==          *c - pointer to the result (inverse) matrix                     ==//
//==          m  - number of rows of the input matrix                         ==//
//==          n  - number of columns of the input matrix                      ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixInv1(float *a, float *c, unsigned char m, unsigned char n)
{
  unsigned char i, j, k, x, y;
  float AB[SYS_ORDER], SP[SYS_ORDER], B[SYS_ORDER];
  float X;
  
  // Calculate the determinant
  X = MatrixDet1(a, m, n);
  X = 1 / X;
  
  // Create the adjugate matrix
  for (i = 0; i < m; i++)
  {
    for (j = 0; j < n; j++)
    {
      for (k = 0; k < m * n; k++)
      {
        B[k] = a[k];
      }
      for (x = 0; x < n; x++)
      {
        B[i * n + x] = 0;
      }
      for (y = 0; y < m; y++)
      {
        B[m * y + j] = 0;
      }
      B[i * n + j] = 1;
      SP[i * n + j] = MatrixDet1(B, m, n);
      AB[i * n + j] = X * SP[i * n + j];
    }
  }
  // Transpose the adjugate matrix to get the inverse
  MatrixTrans(AB, c, m, n);
}


//==============       Matrix Operations       =============//
#include "matrix.h"
#include "stdlib.h"
#include "math.h"
#include "kalman.h"

//============================================================================//
//==                      Gauss-Jordan Matrix Inversion                      ==//
//============================================================================//
//== Description: Inverts an n*n matrix using Gauss-Jordan elimination.       ==//
//==              This method modifies the input matrix to its inverse.       ==//
//== Parameters:                                                              ==//
//==          *a - pointer to the input matrix                                ==//
//==          n  - dimension of the matrix                                    ==//
//== Returns:    - unsigned char (1 if successful, 0 if not)                  ==//
//============================================================================//
unsigned char Gauss_Jordan(float *a, unsigned char n)
{
    signed char i, j, k, l, u, v;
    signed char is[C_ROW]; // Array to hold row swaps
    signed char js[C_ROW]; // Array to hold column swaps
    float d, p;

    for (k = 0; k <= n-1; k++)
    {
        d = 0.0;
        for (i = k; i <= n-1; i++)
        {
            for (j = k; j <= n-1; j++)
            {
                l = i * n + j;
                p = fabs(a[l]);
                if (p > d)
                {
                    d = p; 
                    is[k] = i; 
                    js[k] = j;
                }
            }
        }
        if (d + 1.0 == 1.0) // If matrix is singular
        {
            return 0; // Indicate failure
        }
        if (is[k] != k) // Swap rows
        {
            for (j = 0; j <= n-1; j++)
            {
                u = k * n + j;
                v = is[k] * n + j;
                p = a[u]; 
                a[u] = a[v]; 
                a[v] = p;
            }
        }
        if (js[k] != k) // Swap columns
        {
            for (i = 0; i <= n-1; i++)
            {
                u = i * n + k;
                v = i * n + js[k];
                p = a[u]; 
                a[u] = a[v]; 
                a[v] = p;
            }
        }
        l = k * n + k;
        a[l] = 1.0 / a[l]; // Invert pivot element
        for (j = 0; j <= n-1; j++)
        {
            if (j != k)
            {
                u = k * n + j;
                a[u] = a[u] * a[l];
            }
        }
        for (i = 0; i <= n-1; i++)
        {
            if (i != k)
            {
                for (j = 0; j <= n-1; j++)
                {
                    if (j != k)
                    {
                        u = i * n + j;
                        a[u] = a[u] - a[i * n + k] * a[k * n + j];
                    }
                }
            }
        }
        for (i = 0; i <= n-1; i++)
        {
            if (i != k)
            {
                u = i * n + k;
                a[u] = -a[u] * a[l];
            }
        }
    }
    for (k = n-1; k >= 0; k--)
    {
        if (js[k] != k)
        {
            for (j = 0; j <= n-1; j++)
            {
                u = k * n + j;
                v = js[k] * n + j;
                p = a[u]; 
                a[u] = a[v]; 
                a[v] = p;
            }
        }
        if (is[k] != k)
        {
            for (i = 0; i <= n-1; i++)
            {
                u = i * n + k;
                v = i * n + is[k];
                p = a[u]; 
                a[u] = a[v]; 
                a[v] = p;
            }
        }
    }
    
    return 1; // Indicate success
}

//============================================================================//
//==                        Calculate A * B * A^T                            ==//
//============================================================================//
//== Description: Calculates the product of A * B * A^T for an n*n matrix.    ==//
//== Parameters:                                                              ==//
//==          *a - pointer to matrix A                                        ==//
//==          *b - pointer to matrix B                                        ==//
//==          *c - pointer to the result matrix                               ==//
//==          n  - dimension of the matrices                                  ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixCal1(float *a, float *b, float *c, unsigned char n)
{
    float Temp1[4] = {0}; // Temporary storage for intermediate multiplication
    float Temp2[4] = {0}; // Temporary storage for transpose

    // Calculate A * B and store in Temp1
    MatrixMul(a, b, Temp1, n, n, n);

    // Transpose A and store in Temp2
    MatrixTrans(a, Temp2, n, n);

    // Calculate Temp1 * Temp2 (which is A * B * A^T) and store in c
    MatrixMul(Temp1, Temp2, c, n, n, n);
}

//============================================================================//
//==                        Calculate A * B * A^T                            ==//
//============================================================================//
//== Description: Calculates the product of A * B * A^T for matrices with     ==//
//==              different dimensions.                                       ==//
//== Parameters:                                                              ==//
//==          *a - pointer to matrix A                                        ==//
//==          *b - pointer to matrix B                                        ==//
//==          *c - pointer to the result matrix                               ==//
//==          m  - number of rows of matrix A                                 ==//
//==          n  - number of columns of matrix A and rows of matrix B         ==//
//== Returns:    - void                                                       ==//
//============================================================================//
void MatrixCal2(float *a, float *b, float *c, unsigned char m, unsigned char n)
{
    float Temp1[2] = {0}; // Temporary storage for intermediate multiplication
    float Temp2[2] = {0}; // Temporary storage for transpose

    // Calculate A * B and store in Temp1
    MatrixMul(a, b, Temp1, m, n, n);

    // Transpose A and store in Temp2
    MatrixTrans(a, Temp2, m, n);

    // Calculate Temp1 * Temp2 (which is A * B * A^T) and store in c
    MatrixMul(Temp1, Temp2, c, m, n, m);
}



