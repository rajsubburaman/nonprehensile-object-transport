#include <kdl_ros_control/dataFilter.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <math.h>
#include <Eigen/SVD>
#include <string>

dataFilter::dataFilter()
{

}

dataFilter::~dataFilter()
{

}

double dataFilter::median(const VectorXd &y)
{
    //std::cout<<"Enters median !"<<std::endl;
    unsigned int size= y.size();
    std::vector<double> v;// = new double[size];//( y+start, y+start+stop );
    for(int i=0;i<size;i++)
    {
        v.push_back(y(i));
    }
    sort(v.begin(),v.end());
    double M;
    if(size%2!=0)
    {   // Uneven
        M   = v[(size-1)/2];
    }
    else
    {            //Even
        M   = (v[(size/2)]+v[(size/2)-1])/2;
    }
    //std::cout<<"Median: "<<M<<std::endl;
    return(M);
}

void dataFilter::medfilt1(const VectorXd &y, const double &w, VectorXd &x)
{
    //std::cout<<"Enters medfilt !!!"<<std::endl;
    double _w = w;
    VectorXd tempY, tempM;
    MatrixXd tempX;
    VectorXd temp1, temp2, temp3, temp4;
    double w2,s0,sl;
    unsigned int n;
    tempY = y.transpose();
    w2 = floor(_w/2);
    _w = 2*w2 + 1;
    n = tempY.size();
    tempX = MatrixXd::Zero(_w,(n+_w-1));

    s0 = tempY(0);
    sl = tempY(n-1);
    tempM.resize(n+_w-1);
    tempM.setZero(n+_w-1);

    for(unsigned int i=0;i<_w;i++)
    {

        temp1.resize(i);
        temp1.setOnes(i);
        temp2.resize(_w-i-1);
        temp2.setOnes(_w-i-1);
        temp3.resize(i+y.size()+_w-i-1);
        temp3.setZero(i+y.size()+_w-i-1);
        temp3.head(i) = s0*temp1;
        temp3.tail(_w-i-1) = sl*temp2;
        temp3.segment(i,y.size()) = tempY;

        tempX.row(i) = temp3 ;
    }
    temp4.resize(tempX.rows());
    temp4.setZero(tempX.rows());
    for(unsigned int j=0;j<tempX.cols();j++)
    {

        tempM(j) = median(tempX.col(j));
    }
    //std::cout<<"Problem here !!"<<std::endl;
    //std::cout<<"rows: "<<w2+1<<std::endl;
    //std::cout<<"cols: "<<w2+n-(w2+1)<<std::endl;
    //std::cout<<"tempM size: "<<tempM.rows()<<"x"<<tempM.cols()<<std::endl;
    x = tempM.segment(w2+1,w2+n-(w2+1)+1);
    //std::cout<<"Exit medfilt !!!"<<std::endl;
}

void dataFilter::medfilt1_sw(const VectorXd &y, const double &w, VectorXd &x)
{
    //std::cout<<"Enters medfilt !!!"<<std::endl;
    double _w = w;
    VectorXd tempY1, tempM;
    MatrixXd tempX;
    VectorXd temp1, temp2, temp3, temp4;
    unsigned int n;
    int ind1=0, ind2=0;
    n = y.size();

    tempY1.resize(n);
    tempY1 = y;

    for(unsigned int i=0;i<n;i++)
    {
        /*if((i>=0)&&(i<=5))
            std::cout<<"tempY1(i) before medfilt: "<<tempY1(i)<<std::endl;*/
        ind1 = i-w;
        if(ind1<0)
            ind1 = i;
        ind2 = i+w;
        if(ind2>=n)
            ind2 = n-1;
        temp3.resize(ind2-ind1+1);
        temp3.setZero(ind2-ind1+1);
        temp3 = y.segment(ind1,ind2-ind1+1);
        tempY1(i) = median(temp3);
        /*if((i>=0)&&(i<=5))
            std::cout<<"tempY1(i) after medfilt: "<<tempY1(i)<<std::endl;*/
    }
    x.resize(tempY1.size());
    x = tempY1;
}


void dataFilter::hampel(const VectorXd &y, const double &k, const double &t0, std::vector<unsigned int> &index, VectorXd &x)
{

    //std::cout<<"Enters hampel filter"<<std::endl;
    unsigned int n = y.size();
    x.resize(n);
    x = y;
    //std::cout<<"x size: "<<x.size()<<std::endl;
    //std::cout<<"y size: "<<y.size()<<std::endl;
    double L = 1.4826;
    double y0, S0;
    VectorXd tempY0, tempY2;
    MatrixXd tempY;

    for(unsigned int i=k+1; i<n-k; i++)
    {
        tempY0.setConstant((i+k-i+k+1),y0);
        y0 = median(y.segment(i-k,(i+k-i+k+1)));
        tempY = MatrixXd::Zero(1,(i+k-i+k+1));
        tempY = y.segment(i-k,(i+k-i+k+1))-tempY0;
        tempY2.resize(tempY.cols());
        tempY2 = tempY.cwiseAbs();
        S0 = L*median(tempY2);
        if(std::abs(y(i)-y0)>(t0*S0))
        {
            x(i) = y0;
            index.push_back(i);
        }
    }
    //std::cout<<"Exits hampel filter"<<std::endl;
}


/*void dataFilter::hampel_sw(const VectorXd &y, const double &k, const double &t0, std::vector<unsigned int> &index, VectorXd &x)
{
    //std::cout<<"Enters hampel_sw filter"<<std::endl;
    unsigned int n = y.size();
    int ind1 = 0, ind2 = 0;
    x.resize(n);
    x = y;
    //std::cout<<"x size: "<<x.size()<<std::endl;
    //std::cout<<"y size: "<<y.size()<<std::endl;
    double L = 1.4826;
    double y0, S0, diff;
    VectorXd tempY0, tempY2;
    MatrixXd tempY;

    for(unsigned int i=0; i<n; i++)
    {
        //std::cout<<"Element -------------"<<i<<std::endl;
        ind1 = i-k;
        if(ind1<0)
            ind1 = i;
        ind2 = i+k;
        if(ind2>=n)
            ind2 = n-1;
        //std::cout<<"ind1: "<<ind1<<std::endl;
        //std::cout<<"ind2: "<<ind2<<std::endl;
        y0 = median(y.segment(ind1,(ind2-ind1+1)));
        tempY0.setConstant((ind2-ind1+1),y0);
        //std::cout<<"tempY0: "<<std::endl;
        //std::cout<<tempY0.transpose()<<std::endl;
        //std::cout<<"Problem is here !!"<<std::endl;
        tempY = MatrixXd::Zero(1,(ind2-ind1+1));
        tempY = y.segment(ind1,(ind2-ind1+1))-tempY0;
        tempY2.resize(tempY.cols());
        tempY2 = tempY.cwiseAbs();
        //std::cout<<"tempY2: "<<std::endl;
        //std::cout<<tempY2.transpose()<<std::endl;
        S0 = L*median(tempY2);

        diff = std::abs(y(i)-y0);
        S0 = t0*S0;
        //if((i>=0)&&(i<=5))
        //{
        //std::cout<<"--------------------"<<i<<"---------------------"<<std::endl;
        //std::cout<<"Median of tempY2: "<<median(tempY2)<<std::endl;
        //std::cout<<"S0: "<<S0<<std::endl;
        //std::cout<<"y(i): "<<y(i)<<std::endl;
        //std::cout<<"y(0): "<<y0<<std::endl;
        //std::cout<<"y(i)-y0: "<<diff<<std::endl;
        //}
        if(diff>S0)
        {
           //std::cout<<"changes the value: "<<i<<std::endl;
            x(i) = y0;
            index.push_back(i);
        }
    }

    //std::cout<<"Exits hampel_sw filter"<<std::endl;
}*/

void dataFilter::hampel_sw(const VectorXd &y, const double &k, const double &t0,VectorXd &x)
{
    //std::cout<<"Enters hampel_sw filter"<<std::endl;
    unsigned int n = y.size();
    int ind1 = 0, ind2 = 0;
    x.resize(n);
    x = y;
    //std::cout<<"x size: "<<x.size()<<std::endl;
    //std::cout<<"y size: "<<y.size()<<std::endl;
    double L = 1.4826;
    double y0, S0, diff;
    VectorXd tempY0, tempY2;
    MatrixXd tempY;

    for(unsigned int i=0; i<n; i++)
    {
        //std::cout<<"Element -------------"<<i<<std::endl;
        ind1 = i-k;
        if(ind1<0)
            ind1 = i;
        ind2 = i+k;
        if(ind2>=n)
            ind2 = n-1;
        //std::cout<<"ind1: "<<ind1<<std::endl;
        //std::cout<<"ind2: "<<ind2<<std::endl;
        y0 = median(y.segment(ind1,(ind2-ind1+1)));
        tempY0.setConstant((ind2-ind1+1),y0);
        //std::cout<<"tempY0: "<<std::endl;
        //std::cout<<tempY0.transpose()<<std::endl;
        //std::cout<<"Problem is here !!"<<std::endl;
        tempY = MatrixXd::Zero(1,(ind2-ind1+1));
        tempY = y.segment(ind1,(ind2-ind1+1))-tempY0;
        tempY2.resize(tempY.cols());
        tempY2 = tempY.cwiseAbs();
        //std::cout<<"tempY2: "<<std::endl;
        //std::cout<<tempY2.transpose()<<std::endl;
        S0 = L*median(tempY2);

        diff = std::abs(y(i)-y0);
        S0 = t0*S0;
        /*if((i>=0)&&(i<=5))
        {
        std::cout<<"--------------------"<<i<<"---------------------"<<std::endl;
        std::cout<<"Median of tempY2: "<<median(tempY2)<<std::endl;
        std::cout<<"S0: "<<S0<<std::endl;
        std::cout<<"y(i): "<<y(i)<<std::endl;
        std::cout<<"y(0): "<<y0<<std::endl;
        std::cout<<"y(i)-y0: "<<diff<<std::endl;
        }*/
        if(diff>S0)
        {
           //std::cout<<"changes the value: "<<i<<std::endl;
            x(i) = y0;
        }
    }

    //std::cout<<"Exits hampel_sw filter"<<std::endl;
}

void dataFilter::sgfilter(const VectorXd &_x, const unsigned int &_Ml, const unsigned int &_Mr, const unsigned int &_N, VectorXd &_y)
{
    double len = _x.size();
    VectorXd xn, d;
    unsigned int xnSize = len + _Ml + _Mr;
    xn = VectorXd::Zero(xnSize);
    xn.segment(_Ml,len) = _x;
    _y.resize(len);
    _y.setZero();
    unsigned int dSize = _Ml + _Mr + 1;
    d = VectorXd::Zero(dSize);
    double tempV = _Ml;
    for(unsigned int i=0; i<_Ml; i++)
        d(i) = -tempV+i;
    unsigned int sI = _Ml+1;
    
    for(unsigned int j=0; j<_Mr; j++)
        d(sI+j) = j+1;
    //std::cout<<"d: "<<d<<std::endl;
    MatrixXd A;
    A = MatrixXd::Ones(dSize,_N+1);
    
    VectorXd temp_d;
    temp_d = VectorXd::Zero(dSize);
    for(unsigned int i=0; i<_N; i++)
    {
        for(unsigned int j=0; j<dSize; j++)
            temp_d(j) = std::pow(d(j),i+1);
        //std::cout<<"temp_d: "<<temp_d<<std::endl;
        A.col(i+1) = temp_d;
    }
    //std::cout<<"A:"<<std::endl;
    //std::cout<<A<<std::endl;
    MatrixXd H, temp1, temp;
    H = MatrixXd::Zero(_N+1,dSize);
    temp = MatrixXd::Zero(_N+1,_N+1);
    temp1 = MatrixXd::Zero(_N+1,_N+1);
    temp1 = A.transpose()*A;
    //std::cout<<"temp1: "<<temp1<<std::endl;
    temp = rightPseudoInverse(temp1);
    //std::cout<<"temp: "<<temp<<std::endl;
    H = temp*A.transpose();
    //std::cout<<"H: "<<std::endl;
    //std::cout<<H<<std::endl;
    VectorXd in;
    for(unsigned int j=0; j<len; j++)
    {
        in.resize(_Mr+_Ml+j+1);
        in.setZero();
        in = xn.segment(j,dSize);
        _y(j) = H.row(0)*in;        
    }
}

void dataFilter::FiltCheck()
{
    VectorXd A(50);
    A << 790.275, 811.183, 817.199,	826.022, 833.721, 835.186, 883.323,	802.286, 788.742, 817.712,
         816.267, 773.404, 754.110,	734.819, 734.819, 722.327, 684.018,	695.919, 613.337, 587.674,
         594.368, 618.941, 618.941,	592.146, 582.513, 579.853, 586.304,	594.590, 594.590, 594.774,
         597.713, 574.953, 572.526,	594.130, 595.335, 588.016, 579.234, 573.883, 572.797, 574.373,
         574.373, 558.359, 546.299,	543.214, 544.175, 533.540, 507.191,	507.191, 483.451, 480.442;
    //A << -1.162, 0.0963, -0.289, 1.245, -1.299, 1.828, -1.353, 0.389, 0.857, 3.101;
    VectorXd A_h, A_s;
    A_h.resize(A.size());
    A_s.resize(A.size());
    //std::vector<unsigned int> h_ind;

    //hampel_sw(A,11,1,h_ind,A_h);
    hampel_sw(A,11,1,A_h);
    std::cout<<"Before hampel filtering:"<<std::endl;
    std::cout<<A.transpose()<<std::endl;
    std::cout<<"After hampel filtering:"<<std::endl;
    std::cout<<A_h.transpose()<<std::endl;
    medfilt1_sw(A_h,11,A_s);
    std::cout<<"After median filtering:"<<std::endl;
    std::cout<<A_s.transpose()<<std::endl;

}

