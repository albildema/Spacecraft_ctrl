
clear   
clc

% general calculation for the exxercises

%requierement
%dead band limits 0.25°
edb = 0.05; %edb was selected because give the best performances.
%on time thruster , physical limitation
ton = 0.02; 


%tune parameter, the explanation is on the exercises 2 file
uon = 0.45;
uoff = 0.15;

%for the formula (slides)
Kf = uon/edb

var = log(1-((uon-uoff)/(2*Kf)));

tao_1 = -ton/var

