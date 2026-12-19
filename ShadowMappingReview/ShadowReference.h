#pragma once
#include <algorithm>
#include <cmath>
namespace ShadowReference {
struct Map { int widthMetres; int centreAhead; };
constexpr Map nearMap{600,100}, middleMap{1800,350}, farMap{5000,1200};
inline double lightDistance(double width) {return std::max(500.,width*.75);}
inline double clipSnap(double clip,int pixels) {
    const double scale=pixels*.5;
    return pixels>0 ? (std::round(clip*scale)-clip*scale)/scale : 0.;
}
inline float bias(Map m,int pixels) {
    return static_cast<float>(std::clamp(.5*m.widthMetres/std::max(1,pixels)/(2*lightDistance(m.widthMetres)-1),.000015,.00075));
}
}
