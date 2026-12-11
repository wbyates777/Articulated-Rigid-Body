/*! 
 
         $$$$$$$$$$$$$$$$$$$$$$$$
         $   AMatrix.h - defs   $
         $$$$$$$$$$$$$$$$$$$$$$$$

 @file AMatrix.h
 @ingroup Model
 date 01/10/26
 
 by W.B. Yates
 
 ---
 
 @brief A simple, disposable 2D structure to hold calculated values.
 
*/

#ifndef AMATRIX_H
#define AMATRIX_H


#include <iostream>
#include <vector>


template <typename T>
class AMatrix
{

public:
    
    AMatrix(void) : m_rows(0), m_cols(0), m_data() {}
    AMatrix(int rows, int cols) : m_rows(rows), m_cols(cols), m_data(rows * cols) {}
    AMatrix(int rows, int cols, const T& val) : m_rows(rows), m_cols(cols), m_data(rows * cols, val) {}
    ~AMatrix(void)=default;
    
    void
    clear( void )
    {
        m_rows = m_cols = 0;
        m_data.clear();
    }
    
    void 
    set(int rows, int cols, const T& val = T()) 
    {
        m_rows = rows; m_cols = cols;
        m_data.assign(rows * cols, val);
    }
    
    void 
    set(const T& val)
    {
        std::fill(m_data.begin(), m_data.end(), val);
    }

    class BRowProxy 
    {
        public:
            BRowProxy(T* ptr) : row_ptr(ptr) {}
            T& operator[](int c) { return row_ptr[c]; }
        private:
            T* row_ptr;
    };

    class BConstRowProxy 
    {
        public:
            BConstRowProxy(const T* ptr) : row_ptr(ptr) {}
            const T& operator[](int c) const { return row_ptr[c]; }
        private:
            const T* row_ptr;
    };
    
    BRowProxy 
    operator[](int r)  { return BRowProxy(&m_data[r * m_cols]); }

    BConstRowProxy 
    operator[](int r) const { return BConstRowProxy(&m_data[r * m_cols]); }
    
    BScalar&
    operator[](int r, int c) { return &m_data[(r * m_cols) + c]; }
    
    const BScalar&
    operator[](int r, int c) const { return &m_data[(r * m_cols) + c]; }
    
    int 
    rows( void ) const { return (int) m_rows; }
    
    int 
    cols( void ) const { return (int) m_cols; }

    T* 
    data( void ) { return m_data.data(); }
    
    const T* 
    data( void ) const { return m_data.data(); }
    
    bool 
    operator!=( const AMatrix<T> &rhs ) const { return !(*this == rhs); }
    
    bool 
    operator==( const AMatrix<T> &rhs ) const { return m_rows == rhs.m_rows && m_cols == rhs.m_cols && m_data == rhs.m_data; } 
    
private:
   
    int m_rows;
    int m_cols;
    std::vector<T> m_data;
};


namespace arb {

    template <class T>
    AMatrix<T> transpose( const AMatrix<T>& m )
    {
        AMatrix<T> retVal(m.cols(), m.rows());
        for (int i = 0; i < m.rows(); ++i)
        {
            for (int j = 0; j < m.cols(); ++j)
            {
                retVal[j][i] = m[i][j];
            }
        }
        return retVal;
    }

}

template <class T>
std::vector<T>
operator*( const AMatrix<T> &m, const std::vector<T> &v )
{
    assert(m.cols() == v.size());

    std::vector<T> retVal(m.rows(), T());
    for ( int i = 0; i < m.rows(); ++i )
        for ( int j = 0; j < m.cols(); ++j )
            retVal[i] += m[i][j] * v[j];
    return retVal;

}

template <class T>
std::vector<T>
operator+( const std::vector<T> &v, const std::vector<T> &u )
{
    assert(v.size() == u.size());

    std::vector<T> retVal(v.size());
    for ( int i = 0; i < v.size(); ++i )
        retVal[i] = v[i] + u[i];
    return retVal;

}

template <class T>
std::vector<T>
operator-( const std::vector<T> &v, const std::vector<T> &u )
{
    assert(v.size() == u.size());

    std::vector<T> retVal(v.size());
    for ( int i = 0; i < v.size(); ++i )
        retVal[i] = v[i] - u[i];
    return retVal;

}


template <class T>
std::ostream&
operator<<( std::ostream& ostr, const AMatrix<T>& m ) 
{
    ostr << m.rows() << ' ' << m.cols() << '\n';
    for (int i = 0; i < m.rows(); ++i)
    {
        for (int j = 0; j < m.cols(); ++j)
        {
            ostr << m[i][j] << ' ';
        }
        ostr << '\n';
    }
    ostr << '\n';
    return ostr;
}

template <class T>
std::istream&
operator>>( std::istream& istr, AMatrix<T>& m )
{
    int r = 0, c = 0;
    istr >> r;
    istr >> c;
    
    m.set(r,c);    
    for (int i = 0; i < m.rows(); ++i)
    {
        for (int j = 0; j < m.cols(); ++j)
        {
            istr >> m[i][j];
        }
    }
    return istr;
}


typedef AMatrix<BScalar> BMatrix;

#endif // AMATRIX_H 


