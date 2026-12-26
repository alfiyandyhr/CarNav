/* "ALF MAP 4.0" */
/* compile: using makefile */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <unistd.h> 
#include <GL/glfw.h>
#include <FTGL/ftgl.h>

#define CrossingNumber 100	//The number of crossings = 100
#define MaxName 50		//The maximum number of characters = 50(half-width)
#define Radius_Marker 0.08	//The radius of a moving object
#define Radius_Marker2 0.03 	//The radius of initial position and goal
#define PI 3.14159265
#define KeyboardInput 36

/* Keyboard Input  */
#define GLFW_KEY_W 87
#define GLFW_KEY_S 83
#define GLFW_KEY_D 68
#define GLFW_KEY_A 65
#define GLFW_KEY_Q 81
#define GLFW_KEY_R 82
#define GLFW_KEY_E 69

#define GLFW_MOUSE_BUTTON_1 0
#define GLFW_MOUSE_BUTTON_2 1
#define GLFW_MOUSE_BUTTON_LEFT  GLFW_MOUSE_BUTTON_1
#define GLFW_MOUSE_BUTTON_RIGHT GLFW_MOUSE_BUTTON_2

/* Setting up the the real dimension */
double ORIGIN_X = 0.0;
double ORIGIN_Y = 0.0;
double REAL_SIZE_X = 20.0;
double REAL_SIZE_Y = 20.0;
float zoom = 0;
double rot_cons = 0.0;

/* Window size */
int width = 1366, height = 768;

double z_angle = 0.0;		//the angle with respect to z-axis
double currentangle = 0.0;	//define the current angle as we will move to the next crossing
double z_angle_increment = 0.0; //angle increment when you rotate to move to the next crossing
double prev_angle = 0.0;	//define the current angle as we have moved from the previous crossing

/* Mouse clicking */
int current_state = -1;
int prev_state = -1;
int prev2_state = -1;

/* The coordinate of the moving car */
double vehicle_x = 0.0;
double vehicle_y = 0.0;

int vehicle_edgeFrom=-1;/* The position of the moving object on the path 
                      	(it represents that this is the n-th road) */
int vehicle_edgeTo;	/* The position of the moving object on the path 
                        (it represents that this is the n-th road) */

/* The number of crossing */
int crossing_number;

/* automatic navigation */
int auto_nav;
// 1: entering automatic navigation
// 0: clicking on the map mode

/* It says whether we have to rotate or not */
int rotationflag = 1; //1: true 0: not true

/* It says whether the start and the end have been defined */
int click_start = 0;  //1: true 0: not true
int click_goal = 0;   //1" true 0: not true

/* The initial position and the destination */
int vehicle_initial=-1;
int vehicle_goal=-1;

/* Method Selection */
int method=-1;
//1. Crossing ID
//2. Crossing name
//3. Nearest crossing

/* Definition of data structure  */
typedef struct
{
	double x,y;	/* Position on the map (cartesian coordinate) */
} position;		/* A structure that represents positions  */

typedef struct			/* to store information about the crossing  */
{
	int id;			/* ID number of the crossing */
	position pos;		/* position of the crossing */
	char name[MaxName];	/* crossing name */
	double wait;		/* average wait time */
	int points;		/* number of converging road(s) */
	int next[5];		/* nearest crossing ID (max 5) */
	int visited;		/* It tells whether a crossing has been visited or not */
				/* 0 = not visited yet, 1 = visited already */
	double distance;	/* the distance from origin (for Dijkstra algorithm) */
	int nextstep;		/* showing the route for Dijkstra algorithm */
	int selected;		/* the result of search, 1 for selected, 0 for not selected  */	
} crossing;

/* Dealing with Search box input */
typedef struct
{
	int print[4];	
} searchbox;

searchbox input[KeyboardInput];

/* Dealing with searchbox input state*/
int keyboard_state = 1;
int searchbox_state = 1;
int click_search_start = 0;
int click_search_goal = 0;

/* Defining necessary variables to store information  */
crossing cross[CrossingNumber];

/* Reading the file  */
int map_read(char *filename)
{
	FILE *fp;		
	int i,j;		/* i,j as general counter  */
	int crossing_number;	/* the number of crossing(s) which exists in the file */

	fp = fopen(filename, "r");	/* open the file to read */

	if(fp == NULL)		/* if the file does not exist  */
	{
		printf("*** opening file %s error ***", filename);
		return 0;
	}
	
	fscanf(fp, "%d", &crossing_number); /* reading the number of crossing(s) which exists in the file */

	for(i=0;i<crossing_number;i++)	/* reading the information for every crossing  */
	{
		fscanf(fp, "%d,%lf,%lf,%lf,%[^,],%d",
		&(cross[i].id),&(cross[i].pos.x),&(cross[i].pos.y),
		&(cross[i].wait),cross[i].name, &(cross[i].points));

		for(j=0;j<cross[i].points;j++)
		{
			fscanf(fp, ",%d", &cross[i].next[j]);
		}
	}	

fclose(fp);		/* close the file  */
return crossing_number;	/* give the number of existing crossing */
}

/* Draw a line */
void line(double x1, double y1, double x2, double y2)
{
	glBegin(GL_LINES);
	glEnable(GL_LINE_SMOOTH);
	glVertex2d(x1,y1);
	glVertex2d(x2,y2);
	glEnd();
}

/* Draw a solid rectangular */
void rectangle(double x1, double y1, double x2, double y2, double x3, double y3, double x4, double y4)
{
	glBegin(GL_POLYGON);
	glEnable(GL_LINE_SMOOTH);
	glVertex2d(x1, y1);
	glVertex2d(x2, y2);
	glVertex2d(x3, y3);
	glVertex2d(x4, y4);
	glEnd();
}

/* Draw a circle */
void circle(long double x, long double y, long double r)
{
	int const N = 80; /* Draw a circle using line segments by dividing the circumference into 50 pieces */
	int i;

	glBegin(GL_POLYGON);
	glEnable(GL_POINT_SMOOTH);
	glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);
	for (i = 0; i < N; i++)
		glVertex2d(x + cos(2 * M_PI * i / N) * r, y + sin(2 * M_PI * i / N) * r);
	glEnd();
}

/* Draw an arrow as a moving car */
void arrow (double x, double y, double r)
{
  	glBegin(GL_POLYGON);
	glEnable(GL_POINT_SMOOTH);
	glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);
  	glVertex2d(x , y + r);
  	glVertex2d(x+(r*sin(PI/3)) , y -(r*cos(PI/3)));
  	glVertex2d(x , y );
  	glVertex2d(x-(r*sin(PI/3)) , y -(r*cos(PI/3)));	     
  	glEnd();     
}

/* Draw a destination */
void destination_drawing(double x, double y, double r)
{
	int i;
	glBegin(GL_POLYGON);
	for(i=0;i<20;i++)
	glVertex2d(x + r*(1-cos(M_PI/2 * i/20)), y + r*sin(M_PI/2 * i/20));
	for(i=0;i<20;i++)
	glVertex2d(x - r*(1-cos(M_PI/2 * i/20)), y + r*sin(M_PI/2 * i/20));
	for(i=0;i<40;i++)
	glVertex2d(x + r*cos(M_PI * i/40), y + r*(1+sin(M_PI * i/40)));

	glEnd();
}

#ifndef FONT_FILENAME
/* The file name of the fonts that are available on the training server */
#define FONT_FILENAME "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf" 
#endif
FTGLfont *font; /* A pointer that points to the read fonts */

/*  Setting up fonts */
void setupfont()
{
	font = ftglCreateExtrudeFont(FONT_FILENAME);
	if(font==NULL)
	{
		perror(FONT_FILENAME);
	fprintf(stderr, "could not load font\n");
		exit(1);
	}
	ftglSetFontFaceSize(font, 24, 24);
	ftglSetFontDepth(font, 0.01);
	ftglSetFontOutset(font, 0, 0.1);
	ftglSetFontCharMap(font, ft_encoding_unicode);
}

/* Draw strings */
void outtextxy(double x, double y, char const *text)
{
	double const scale = 0.01;
	glPushMatrix();
	glTranslated(x, y, 0.0);
	glScalef(REAL_SIZE_X/12, REAL_SIZE_X/12, REAL_SIZE_X/12);
	
	if(rotationflag == 1)   //when the object has to rotate
	{
     
	  if(fabs(z_angle) >= fabs(10.0*z_angle_increment))
	    {
	      glRotatef(-currentangle, 0.0, 0.0, 1.0);
	    }
	  else
	    {
	      glRotatef(-(prev_angle+z_angle), 0.0, 0.0, 1.0);
	    }
	}
      	else			//when the object does not rotate
	{
	  glRotatef(-currentangle, 0.0, 0.0, 1.0); 
	}

	glScaled(scale, scale, scale);
	ftglRenderFont(font, text, FTGL_RENDER_ALL);
	glPopMatrix();
}

/* Draw strings for search box */
void search_box_text(int x, int y, double const scale, char const *text)
{
	glPushMatrix();
	glTranslated(x, y, 0);
        glScaled(scale, scale, scale);
	ftglRenderFont(font, text, FTGL_RENDER_ALL);
	glPopMatrix();
}

/* Calculating distance between two points */
double distance(int a, int b)
{
  return hypot(cross[a].pos.x-cross[b].pos.x, cross[a].pos.y-cross[b].pos.y);
}

/* Find the shortest path */
void Dijkstra (int start, int goal, int crossing_number)
{
	int a = goal;		//crossing iteration, start to iterate from the 'goal'
	int i,j,k;		//counters
	double min_dist = 1e100;//some large number to decide the next nearest crossing

	for(i=0;i<crossing_number;i++)
	{
	    cross[i].distance = 1e100;
	    cross[i].visited = 0;
	}

	cross[goal].distance = 0;  //we want to find the shortest distance FROM the goal TO the start
  	cross[goal].nextstep = -1; //it is because 'goal' is the last crossing
  
 	while(cross[start].visited == 0)
 	{
 	    for(i=0;i<cross[a].points;i++)   //checking the neighbors
	    {
	        k = cross[a].next[i];  
	        if(distance(a, k)+cross[a].distance < cross[k].distance)
		{
		    cross[k].distance = cross[a].distance + distance(a, k);
	   	    cross[k].nextstep = a;
		}
	    }

	    cross[a].visited = 1;	//cross[a] has been visited
	    min_dist = 1e100;		//refresh the value

      	    for(i=0;i<crossing_number;i++)
	    {
	  	if(cross[i].visited==0)
	        {
	      	    if(cross[i].distance < min_dist)
		    {
		        min_dist=cross[i].distance;
		        a = i;			//jumping to the next crossing
		    }
	        }
	    }   
   	}
}

/* Display road networks */
void map_show(int crossing_number, int draw_the_name)
{
    int i, j;

    for (i = 0; i < crossing_number; i++) /* A loop for each crossing  */
    {
        double x0 = cross[i].pos.x;
        double y0 = cross[i].pos.y;
 	
        /* Draw the name of the crossing */
	if(draw_the_name == 1)
	{		
	    if(i==vehicle_initial||i==vehicle_goal) glColor3f(1.0,1.0,0.2);
            else  glColor3d(1.0, 1.0, 0.0);
	    outtextxy(x0, y0, cross[i].name);
	}
	
	/* Draw the name of crossing for start and goal, if the user uses search box */
	if(draw_the_name == 0)
	{
		if(i==vehicle_initial||i==vehicle_goal)
		{glColor3f(1.0,1.0,0.2);
		outtextxy(x0, y0, cross[i].name);}
	} 

        /* Draw a circle that represents a crossing */
        glColor3d(0.5, 0.5, 1.0);
        circle(x0, y0, Radius_Marker2);

        /* Draw networks */
        glColor3d(0.44, 0.86, 0.58); 
        glBegin(GL_LINES);

        for(j = 0; j < cross[i].points; j++)
	{
            double x1 = cross[ cross[i].next[j] ].pos.x;
            double y1 = cross[ cross[i].next[j] ].pos.y; 
            glVertex2d(x0, y0);
            glVertex2d(x1, y1); 
        }

        glEnd();
    }
}

/* Drawing start and goal after they are defined */
void start_goal(int start, int goal)
{		
	int from, to;
	from = start;

	/* Display the initial position and the goal with red circle */
	glColor3d(1.0, 0.0, 0.0);
	circle(cross[start].pos.x, cross[start].pos.y, Radius_Marker2);
        circle(cross[goal].pos.x, cross[goal].pos.y, Radius_Marker2);

	/* Draw roads from start to goal with red line */
  	glColor3d(1.0, 0.0, 0.0);	
	glBegin(GL_LINES);
  	do
    	{
      	    to = cross[from].nextstep;
      	    glVertex2d(cross[from].pos.x, cross[from].pos.y);
      	    glVertex2d(cross[to].pos.x, cross[to].pos.y);
      	    from = to;
    	}while(to!=goal);
  	glEnd();
}

/* Partial matching crossing name method */
void search_crossing_name(int crossing_number)
{
	int i, id;		/* i = general counter */
	char search_name[256];  /* a crossing name to search  */
	int f=0;		/* to indicate the existence of the crossing  */
	
	scanf("%s",search_name);

	for(i=0;i<crossing_number;i++)	/* searching */
	{
		if(strcasestr(cross[i].name,search_name)!=NULL)
		{	
			cross[i].selected = 1; /* saving the result */
			f = 1;
		}
	}
	
	if(f==0)	/* if 'f' is still zero (meaning that it has not passed the above loop) */
	{
		puts("The data has not been found!");
		return;
	}

	printf("Possible crossing name(s):\n");
	for(i=0;i<crossing_number;i++)
	{
		if(cross[i].selected == 1)
		{
		    printf("Crossing ID: %d; Crossing name = %s;\n", cross[i].id, cross[i].name);
		}
	}

	printf("Input the crossing ID: ");
	scanf("%d", &id);
	for(i=0;i<crossing_number;i++)
	{
		cross[i].selected = 0;
	}
	cross[id].selected = 1;
}
/* Nearest crossing from user's location method */
int search_nearest_crossing(int crossing_number)
{
	int i, a;	/* i = general counter, a = closest distance */
	double x,y;	/* cartesian coordinate */
	float min=1000, distance;

	printf("x = ");
	scanf("%lf", &x);
	printf("y = ");
	scanf("%lf", &y);
		
	for(i=0;i<crossing_number;i++)
	{
		distance = hypot(cross[i].pos.x - x, cross[i].pos.y - y);
		if(min>distance)
		{
			min = distance;
			a = i;	
		}
	}
	printf("The nearest crossing is\n");
	printf("Name of crossing: %s,ID: %d, Distance: %lf\n",
		cross[a].name, cross[a].id, min);
return a;
}

/* Rotate the camera with respect to z-axis  */
void z_rotation(int deg, double xloc, double yloc)
{
  glTranslatef(xloc, yloc, 0);
  glRotatef(deg, 0.0, 0.0, 1.0);
  glTranslatef(-xloc, -yloc, 0);
}

/* To calculate an angle between a line created by a crossing and the next crossing */
int angle_rotation(int from, int to)
{
  double delta_x, delta_y, tan_theta, rotation, degree_value;
  
  delta_x = (cross[to].pos.x)-(cross[from].pos.x);
  delta_y = (cross[to].pos.y)-(cross[from].pos.y);
  
  tan_theta = (delta_y/delta_x);
  degree_value = 180.0 / PI;
  
  if(delta_x>=0) //located in the right side of the moving object
  {
      rotation = 90 - (atan (tan_theta) * degree_value);
  }
  else
  {
      rotation = -90 - (atan (tan_theta) * degree_value);
  }
  
  return rotation;
}

/* Rotate around z_axis when an object arrives at a new crossing */
void cross_rotate(double xloc, double yloc)
{
    if(rotationflag == 1) // when they have to rotate
    { 
      if(fabs(z_angle) >= fabs(10.0*z_angle_increment))
      {
	  rotationflag=0;// as they have rotated, they have to move forward
	  z_rotation(currentangle, xloc, yloc);
	  
      }
      else
      {
	  z_rotation(prev_angle + z_angle, xloc, yloc); 
      }	
    } 
  else			//when they move forward
    {
      z_rotation(currentangle, xloc, yloc); 
    }
}

/* Calculate the angle increment of the next and the next of the next crossing */
double angle_increment (int cross_id)
{
  double theta_1 = angle_rotation(cross_id, cross[cross_id].nextstep);
  double theta_2 = angle_rotation(cross[cross_id].nextstep, cross[cross[cross_id].nextstep].nextstep);
  double deg = 0;
  
  if(theta_1 > 0 && theta_2 > 0)	//both are located in the right side
    {
      deg = theta_2 - theta_1;
    }
  else if (theta_1 < 0 && theta_2 < 0)  //both are located in the left side
    {
      deg = theta_2 - theta_1;
    }
  else if (theta_1 > 0 && theta_1 < 90 && theta_2 < 0 && theta_2 > -90) //theta_1 in quadrant 1, theta_2 in quadrant 2
    {
      deg = theta_2 - theta_1;
    }
  else if (theta_1 >0 && theta_2<0 )	//theta_1 in the right side, theta_2 in the left side
    {
      if(theta_2 < -(180-theta_1))
	{
    
	  deg = 360 + theta_2 - theta_1;
	}
      else
	{
	  deg = theta_2 - theta_1;
	}
    }
  else if (theta_2>0 && theta_1<0)	//theta_1 in the left side. theta_2 in the right side
    {
      if(theta_2 > (180 + theta_1))
	{
	  deg = -360 + theta_2 - theta_1;
	}
      else
	{
	  deg = theta_2 - theta_1;
	}
    }
  else
    {
      deg = theta_2 - theta_1;
    }

  return deg;
  
}

/* mouse clicking */
int mouse_click_left()
{
  
  int click = 0;

  prev2_state = prev_state;
  prev_state = current_state;
  current_state = glfwGetMouseButton(GLFW_MOUSE_BUTTON_LEFT);
  
  if(current_state == GLFW_RELEASE && prev_state == GLFW_PRESS && prev2_state == GLFW_RELEASE)
    {
      click = 1;
    }
  return click;
}

/* Define the mouse position  */
void mouse_coordinates(double x, double y, double* real_x, double* real_y)
{
  *real_x = ORIGIN_X + (x-(width-366)/2)*REAL_SIZE_X/(width-366);
  *real_y = ORIGIN_Y + (height/2-y)*REAL_SIZE_Y/height;
}

/* Click the crossing */
void click_crossing(double real_x, double real_y, int crossing_number)
{
  double r[crossing_number];
  int i;
  int click; 
  
  for(i=0;i<crossing_number;i++)
  {
      r[i]=hypot(real_x-cross[i].pos.x, real_y-cross[i].pos.y); //the distance from mouse position to a crossing

      if(r[i]<(REAL_SIZE_X/20.0)*0.1)		//if the mouse is in between the range
      {
          glColor3f(0.0, 1.0, 0.0);		//green color
	  circle(cross[i].pos.x, cross[i].pos.y, (REAL_SIZE_X/20)*0.2);
	  click = mouse_click_left();
	  if(click == 1)			//if the user clicks the crossing
	  {  
	      if(click_start == 0)
	      {
		  vehicle_initial = i;		//define the start
		  click_start = 1;
	      }
	      else if(click_goal == 0)
	      {
		  vehicle_goal = i;		//define the goal
		  click_goal = 1;
		  Dijkstra (vehicle_initial, vehicle_goal, crossing_number);
		  vehicle_x = cross[vehicle_initial].pos.x;
		  vehicle_y = cross[vehicle_initial].pos.y;
	      }
	    }	  
	}
    }
}

/* Search Method in the console */
void search_method(int crossing_number)
{
    /* Crossing name method */
    if(method == 1)
    {
	printf("\nThe name of the crossing, START: ");
	search_crossing_name(crossing_number);
	for(int i=0;i<crossing_number;i++)
	{
	    if(cross[i].selected == 1)
	    {
		vehicle_initial = cross[i].id;
		click_start = 1;
	    }
	}

	for(int i=0;i<crossing_number;i++)
	{
	    cross[i].selected = 0;
	}

	printf("\nThe name of the crossing, GOAL: ");
	search_crossing_name(crossing_number);
	for(int i=0;i<crossing_number;i++)
	{
	    if(cross[i].selected == 1)
	    {
		vehicle_goal = cross[i].id;
		click_goal = 1;
	    }
	}
    }

    /* Nearest crossing from user's location */
    else if(method == 2)
    {	
	int a;	/* pointing the crossing */
	printf("Input your initial location!(START)\n");
	a = search_nearest_crossing(crossing_number);
	vehicle_initial = cross[a].id; click_start = 1;
	printf("Input your destination location!(GOAL)\n");
	a = search_nearest_crossing(crossing_number);
	vehicle_goal = cross[a].id; click_goal = 1;
    }
    searchbox_state = 1;

}

/* Map initialization */
void map_init()
{
  	glfwGetWindowSize(&width, &height); 	/* Get the size of the current window */
        glViewport(366, 0, width-366, height); 	/* Set the whole window as a viewport */
	
	glClearColor(0.2f, 0.2f, 0.2f, 0.2f);   //grey
    	glClear(GL_COLOR_BUFFER_BIT); 		/* Fill the back buffer with black */
 
  	glMatrixMode(GL_PROJECTION);
    	glLoadIdentity();			 /* Do not convert coordinates except for projection purposes */
	glRotatef(rot_cons,0.0,0.0,1.0);         //Rotation

    	/* Project the space with this range to a viewport */
	glOrtho(ORIGIN_X + REAL_SIZE_X * -0.5, ORIGIN_X + REAL_SIZE_X * 0.5,ORIGIN_Y + REAL_SIZE_Y * -0.5, ORIGIN_Y + REAL_SIZE_Y * 0.5,-1.0, 1.0);

	/* Setup a conversion matrix */
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();             // Do not perform other coordinate conversion
}

/* Search box interface */
void search_box_init()
{

  	glfwGetWindowSize(&width, &height); 	/* Get the size of the current window */
        glViewport(0, 0, width, height); 	/* Set the whole window as a viewport */

	glScissor(0,0,width-1000,height);
		
	glEnable(GL_SCISSOR_TEST);
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    	glClear(GL_COLOR_BUFFER_BIT); 		/* Fill the back buffer with black */
 
  	glMatrixMode(GL_PROJECTION);
    	glLoadIdentity();			 /* Do not convert coordinates except for projection purposes */

    	/* Project the space with this range to a viewport */
	glOrtho(0, width, 0, height,-1.0, 1.0);

	/* Setup a conversion matrix */
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();             // Do not perform other coordinate conversion

	glDisable(GL_SCISSOR_TEST);

	/* Drawing the header */
	glColor3d(0.14,0.14,0.56);
	rectangle(5,680,5,630,361,630,361,680);
	
	/* Drawing the MAP name */
	glColor3d(1.0,1.0,1.0);
	search_box_text(10, 650, 1.0, "ALF MAP 4.0 - by @alfiyandyhr");
	line(0,630,366,630);
	
	/* Drawing the features */
	search_box_text(10,570, 0.8, "Search a crossing by");
	rectangle(200,590,350,590,350,560,200,560);

	/* SEARCHBOX STATE */
	if(searchbox_state == 1)
	{
		glColor3d(0.15,0.15,0.15);
		if(method == -1) search_box_text(240,570,0.6, "click here");
		else if(method == 0) search_box_text(240,570,0.6, "crossing ID");
		else if(method == 1) {search_box_text(230,570,0.6, "crossing name"); if (click_start == 0){goto searchbox_state3;}}
		else if(method == 2) {search_box_text(220,570,0.6, "nearest from you"); if (click_goal == 0){goto searchbox_state3;}}
		
		if(method == 0 || method == 1 || method == 2 || auto_nav == 1)
		{
			glColor3d(1.0,1.0,1.0);
			search_box_text(20, 350, 1.0, "Initial crossing :");
			search_box_text(20, 250, 1.0, "The next crossing :");
			search_box_text(20, 150, 1.0, "Final destination :");
			glColor3d(0.96,0.8,0.69);
			rectangle(20,330,346,330,346,300,20,300);
			rectangle(20,230,346,230,346,200,20,200);
			rectangle(20,130,346,130,346,100,20,100);
			glColor3d(0.15,0.15,0.15);
			if(auto_nav==0){
			    if(click_search_start == 0)
				{search_box_text(30,310,0.6, "click here");}

			    if(click_search_start == 1){
				if (keyboard_state == 1) keyboard1();
				else if (keyboard_state == 2) keyboard2();
					if(keyboard_state==3){define_start_goal();}}
				
			    search_box_text(30,210,0.7,"-");
			
			    if(click_search_goal == 0)
				{search_box_text(30,110,0.6, "click here");}
	
			    if(click_search_goal == 1){
				if (keyboard_state == 3) keyboard3();
				else if (keyboard_state == 4) keyboard4();
					if(keyboard_state==4){define_start_goal();}}
			
			/* PRINTING THE INPUT NUMBERS */
			glColor3f(0.0, 0.0, 0.0);
       			if(input[0].print[0]==1) search_box_text(30,310,0.7,"0");
			if(input[1].print[0]==1) search_box_text(30,310,0.7,"1");
			if(input[2].print[0]==1) search_box_text(30,310,0.7,"2");
			if(input[3].print[0]==1) search_box_text(30,310,0.7,"3");
			if(input[4].print[0]==1) search_box_text(30,310,0.7,"4");
			if(input[5].print[0]==1) search_box_text(30,310,0.7,"5");
			if(input[6].print[0]==1) search_box_text(30,310,0.7,"6");
			if(input[7].print[0]==1) search_box_text(30,310,0.7,"7");
			if(input[8].print[0]==1) search_box_text(30,310,0.7,"8");
			if(input[9].print[0]==1) search_box_text(30,310,0.7,"9");

			if(input[0].print[1]==1) search_box_text(40,310,0.7,"0");
			if(input[1].print[1]==1) search_box_text(40,310,0.7,"1");
			if(input[2].print[1]==1) search_box_text(40,310,0.7,"2");
			if(input[3].print[1]==1) search_box_text(40,310,0.7,"3");
			if(input[4].print[1]==1) search_box_text(40,310,0.7,"4");
			if(input[5].print[1]==1) search_box_text(40,310,0.7,"5");
			if(input[6].print[1]==1) search_box_text(40,310,0.7,"6");
			if(input[7].print[1]==1) search_box_text(40,310,0.7,"7");
			if(input[8].print[1]==1) search_box_text(40,310,0.7,"8");
			if(input[9].print[1]==1) search_box_text(40,310,0.7,"9");

			if(input[0].print[2]==1) search_box_text(30,110,0.7,"0");
			if(input[1].print[2]==1) search_box_text(30,110,0.7,"1");
			if(input[2].print[2]==1) search_box_text(30,110,0.7,"2");
			if(input[3].print[2]==1) search_box_text(30,110,0.7,"3");
			if(input[4].print[2]==1) search_box_text(30,110,0.7,"4");
			if(input[5].print[2]==1) search_box_text(30,110,0.7,"5");
			if(input[6].print[2]==1) search_box_text(30,110,0.7,"6");
			if(input[7].print[2]==1) search_box_text(30,110,0.7,"7");
			if(input[8].print[2]==1) search_box_text(30,110,0.7,"8");
			if(input[9].print[2]==1) search_box_text(30,110,0.7,"9");

        		if(input[0].print[3]==1) search_box_text(40,110,0.7,"0");
			if(input[1].print[3]==1) search_box_text(40,110,0.7,"1");
			if(input[2].print[3]==1) search_box_text(40,110,0.7,"2");
			if(input[3].print[3]==1) search_box_text(40,110,0.7,"3");
			if(input[4].print[3]==1) search_box_text(40,110,0.7,"4");
			if(input[5].print[3]==1) search_box_text(40,110,0.7,"5");
			if(input[6].print[3]==1) search_box_text(40,110,0.7,"6");
			if(input[7].print[3]==1) search_box_text(40,110,0.7,"7");
			if(input[8].print[3]==1) search_box_text(40,110,0.7,"8");
			if(input[9].print[3]==1) search_box_text(40,110,0.7,"9");
		}}
	}

	if(searchbox_state == 2)
	{
		glColor3d(0.96,0.8,0.69);
		rectangle(200,555,350,555,350,525,200,525);
		rectangle(200,520,350,520,350,490,200,490);
		rectangle(200,485,350,485,350,455,200,455);
		glColor3d(0.15,0.15,0.15);
		search_box_text(240, 535, 0.6, "crossing ID");
		search_box_text(230, 500, 0.6, "crossing name");
		search_box_text(220, 465, 0.6, "nearest from you");
	}

	
	if(searchbox_state == 3)
	{
		searchbox_state3:
		glColor3d(1.0,1.0,1.0);
		search_box_text(10,500,1.0, "Please input on your console!");
		search_box_text(10,470,1.0, "Please press 'E'");
		if(glfwGetKey(GLFW_KEY_E)) searchbox_state = 3;
	}
}

/* Clicking on the search box */
void click_search_box(int mouse_x, int mouse_y)
{
int click_true = 0; //not clicked yet

	if(searchbox_state == 1)
	{
		if(method == -1){
			if(mouse_y>117 && mouse_y<160 && mouse_x>200 && mouse_x<350)
			{
				glColor3d(0.0, 1.0, 0.0);
				rectangle(200,590,350,590,350,560,200,560);
				glColor3d(0.15,0.15,0.15);
				search_box_text(240,570,0.6, "click here");	
				click_true = mouse_click_left();
				if(click_true == 1)
				{
					searchbox_state = 2;
				}
			}}
		if(method == 0 || method == 1 || method == 2){
			if(mouse_y>380 && mouse_y<420 && mouse_x>20 && mouse_x<346)
			{
				glColor3d(0.0, 1.0, 0.0);
				rectangle(20,330,346,330,346,300,20,300);
				glColor3d(0.15,0.15,0.15);
				if(auto_nav == 0) {search_box_text(30,310,0.6, "click here");}	
				click_true = mouse_click_left();
				if(click_true == 1)
				{
					click_search_start = 1;
				}
			}
			if(mouse_y>580 && mouse_y<620 && mouse_x>20 && mouse_x<346)
			{
				glColor3d(0.0, 1.0, 0.0);
				rectangle(20,130,346,130,346,100,20,100);
				glColor3d(0.15,0.15,0.15);
				if(auto_nav == 0) {search_box_text(30,110,0.6, "click here");}
				click_true = mouse_click_left();
				if(click_true == 1)
				{
					click_search_goal = 1;
				}
			}}
	}
	else if(searchbox_state == 2)
	{
		if(mouse_y>161 && mouse_y<195 && mouse_x>200 && mouse_x<350)
		{
			glColor3d(0.0, 1.0, 0.0);
			rectangle(200,555,350,555,350,525,200,525);
			glColor3d(0.15,0.15,0.15);
			search_box_text(240, 535, 0.6, "crossing ID");
			click_true = mouse_click_left();
			if(click_true == 1)
			{
				searchbox_state = 1;
				method = 0;
			}
		}
		else if(mouse_y>197 && mouse_y<227 && mouse_x>200 && mouse_x<350)
		{
			glColor3d(0.0, 1.0, 0.0);
			rectangle(200,520,350,520,350,490,200,490);
			glColor3d(0.15,0.15,0.15);
			search_box_text(230, 500, 0.6, "crossing name");
			click_true = mouse_click_left();
			if(click_true == 1)
			{
				searchbox_state = 1;
				method = 1;
			}
		}
		else if(mouse_y>229 && mouse_y<259 && mouse_x>200 && mouse_x<350)
		{
			glColor3d(0.0, 1.0, 0.0);
			rectangle(200,485,350,485,350,455,200,455);
			glColor3d(0.15,0.15,0.15);
			search_box_text(220, 465, 0.6, "nearest from you");
			click_true = mouse_click_left();
			if(click_true == 1)
			{
				searchbox_state = 1;
				method = 2;
			}
		}
	}
}

/* KEYBOARD STATE */
void keyboard1()
{   
    for(int k=0;k<10;k++){
        if(glfwGetKey(48+k)){input[k].print[0] = 1; keyboard_state = 2;}}
}

void keyboard2()
{
    for(int k=0;k<10;k++){
        if(glfwGetKey(48+k)){input[k].print[1] = 1; keyboard_state = 3;}}
}

void keyboard3()
{
    for(int k=0;k<10;k++){
        if(glfwGetKey(48+k)){input[k].print[2] = 1; keyboard_state = 4;}}
}

void keyboard4()
{
    for(int k=0;k<10;k++){
        if(glfwGetKey(48+k)){input[k].print[3] = 1;}}
}

/* DEFINE START AND GOAL, if the user uses search box */
void define_start_goal()
{
	for(int i=0;i<10;i++)
	{
		for(int j=0;j<10;j++)
		{	
			if(input[i].print[0] == 1 && input[j].print[1] == 1)
			{
				vehicle_initial = 10*i + j;
				if(glfwGetKey(GLFW_KEY_ENTER))
				{click_start = 1; input[i].print[0] = 0; input[j].print[1] = 0;}
			}
			if(input[i].print[2] == 1 && input[j].print[3] == 1)
			{
				vehicle_goal = 10*i + j;
				if(glfwGetKey(GLFW_KEY_ENTER)){
				click_goal = 1;
				input[i].print[2] = 0; input[j].print[3] = 0;
		  		Dijkstra (vehicle_initial, vehicle_goal, crossing_number);
		  		vehicle_x = cross[vehicle_initial].pos.x;
		  		vehicle_y = cross[vehicle_initial].pos.y;}
			}
		}
	}
}

/* MAIN FUNCTION  */
int main(void)
{
    char OpenTheMap='y';	//y: yes, n:no


    printf("\nWELCOME to the ALF MAP 4.0\n\n"
	   "This will take you from your current position to your destination.\n");
    printf("Instruction Manual\n"
  	   "* To zoom in or out, use mouse scrolling                                         *\n"
  	   "* To move to the north, press 'w'                                                *\n"
  	   "* To move to the south, press 's'                                                *\n"
           "* To move to the east, press 'd'                                                 *\n"
  	   "* To move to the west, press 'a'                                                 *\n"
  	   "* To search a crossing, use the search box interface!                            *\n"
	   "* Input the INITIAL and FINAL crossing depending on the search method            *\n"
  	   "* To choose start and goal, use mouse left button, and click on the map location *\n"
  	   "* Start is shown as gold circle, goal is shown as old gold destination drawing   *\n"
  	   "* To start navigation mode, press 'spacebar'                                     *\n");

    OpenTheMap_question:
    printf("\nDo you want to open the map now? (y/n). Answer = ");
    scanf("%c", &OpenTheMap);
    if(OpenTheMap == 'n') goto end;
    while(OpenTheMap!='y'&&OpenTheMap!='n'){printf("Wrong input. Try again!");goto OpenTheMap_question;}

    /* Read the map file */
    crossing_number = map_read("map.dat");
    if (crossing_number < 0) 
    {
        fprintf(stderr, "couldn't read map file\n");
        exit (1); 
    }

begin:		//This is the point where the 'restart button' will go back
   
    /* Keyboard information */
    for(int i=0;i<10;i++)
    {
	for(int j=0;j<4;j++)
	{
	    input[i].print[j] = 0; //initially, no key is pressed
	}
    }

ORIGIN_X = 0.0;
ORIGIN_Y = 0.0;
REAL_SIZE_X = 20.0;
REAL_SIZE_Y = 20.0;
zoom = 0;
rot_cons = 0.0;
z_angle = 0.0;		
currentangle = 0.0;	
z_angle_increment = 0.0; 
prev_angle = 0.0;
vehicle_x = 0.0;
vehicle_y = 0.0;
vehicle_edgeFrom=-1;
vehicle_edgeTo;
auto_nav=0;
rotationflag = 1;
click_start = 0;
click_goal = 0;
vehicle_initial=-1;
vehicle_goal=-1;
method=-1;
keyboard_state = 1;
searchbox_state = 1;
click_search_start = 0;
click_search_goal = 0;

/* STARTING THE MAIN FUNCTION */

    int vehicle_stepOnEdge=0;	/* The position of the moving object on the road 
                               	(it represents that this is the n-th step) */

    int crossing[100];	/* It stores the ID of crossings that will be traveled  */

    int  mouse_x, mouse_y;      //mouse position

    double real_x, real_y;	//real mouse position


    int draw_the_name = 1;      //1: if you want to draw the crossing name, 0: if you dont want

    /* Initialize the graphic environment and open a window */
    glfwInit();
    glfwOpenWindow(width, height, 0, 0, 0, 0, 0, 0, GLFW_WINDOW);

    /* Read and configure the font used for drawing strings */
    font = ftglCreateExtrudeFont(FONT_FILENAME); 
    if (font == NULL) 
    {
        perror(FONT_FILENAME);
        fprintf(stderr, "could not load font\n");
        exit (1); 
    }

    ftglSetFontFaceSize(font, 24, 24);
    ftglSetFontDepth(font, 0.01); 
    ftglSetFontOutset(font, 0, 0.1);
    ftglSetFontCharMap(font, ft_encoding_unicode);

/* MAP MODE */
do 
    {		
	/* End when Esc is pressed or the window is closed */
        if (!glfwGetWindowParam(GLFW_OPENED) || glfwGetKey(GLFW_KEY_ESC))
	    break; 
  	
	/* Map Window Initialization */
	map_init();

	/* Display the map */
        map_show(crossing_number, draw_the_name);

	/* Wait until new input is received, get mouse position */
	glfwWaitEvents();
	glfwGetMousePos(&mouse_x, &mouse_y);
	mouse_coordinates(mouse_x-366, mouse_y, &real_x, &real_y);
	click_crossing(real_x, real_y, crossing_number);

	//Draw the start and goal points
	if(click_start == 1)
	    {
	      glColor3f(0.8, 0.498039, 0.196078); //gold
	      circle(cross[vehicle_initial].pos.x, cross[vehicle_initial].pos.y, (REAL_SIZE_X/20)*0.2);
	    }
	if(click_goal == 1)
	    {
	      glColor3f(0.81, 0.71, 0.23); //old gold
	      destination_drawing(cross[vehicle_goal].pos.x, cross[vehicle_goal].pos.y, (REAL_SIZE_X/20)*0.2);
	    }

	//If the start and goal are defined
	if(click_goal==1 && click_start ==1){
	    vehicle_edgeFrom = vehicle_initial ;
	    start_goal(vehicle_initial, vehicle_goal);
	  } 
     
	//Zoom with mouse wheel
	zoom = glfwGetMouseWheel();
	if(zoom < 60)
	    {
	      REAL_SIZE_X = 20.0*((60-zoom)/60);
	      REAL_SIZE_Y = 20.0*((60-zoom)/60);
	    }
        
	/* If the user wants to enter automatic navigation */          
	if (glfwGetKey(GLFW_KEY_SPACE))
	    {
	      auto_nav = 1;
	    }
      
	//Move the camera to the north
	if(glfwGetKey(GLFW_KEY_W))
	    {
	      ORIGIN_Y += (0.5/20)*REAL_SIZE_X;
	    }
	//Move the camera to the south
	if(glfwGetKey(GLFW_KEY_S))
	    {
	      ORIGIN_Y -= (0.5/20)*REAL_SIZE_Y;
	    }
	//Move the camera to the east
	if(glfwGetKey(GLFW_KEY_D))
	    {
	      ORIGIN_X += (0.5/20)*REAL_SIZE_X;
	    } 
	//Move the camera to the west
	if(glfwGetKey(GLFW_KEY_A))
	    {
	      ORIGIN_X -= (0.5/20)*REAL_SIZE_Y;
	    }

	//Rotate the camera around z-axis
	if(glfwGetKey(GLFW_KEY_R))
	    {
	      rot_cons = rot_cons + 5.0;
	    }

	//Draw or not to draw the crossing name
	if(glfwGetKey(GLFW_KEY_Q))
	    {
	      if (draw_the_name == 1) draw_the_name = 0;
	      else if (draw_the_name == 0) draw_the_name = 1;
	    }

	  /* Search box initialization */
          search_box_init();

	  //Draw the start and goal
	  if(click_start == 1)
	    {
	      glColor3f(0.0, 0.0, 0.0);
	      search_box_text(30,310,0.7,cross[vehicle_initial].name);
	    }
	  if(click_goal == 1)
	    {
	      glColor3f(0.0, 0.0, 0.0);
	      search_box_text(30,110,0.7,cross[vehicle_goal].name);
	    }

	  click_search_box(mouse_x, mouse_y);

	  if((method == 1|| method == 2) && searchbox_state == 3)
	  {
		search_method(crossing_number);
	  }
//please
	  glfwSwapBuffers(); //swap the buffer

	  usleep(0.001*100);
    }while(auto_nav == 0);
	 
    /* Defining the path that will be traveled  */
    Dijkstra(vehicle_initial, vehicle_goal, crossing_number);
  
    int id = vehicle_initial;	/* used to iterate the crossing ID when storing path information  */
    
    /* Storing the crossing ID of nextstep vector */
    int ordinal = 0;		/* Ordinal number of crossing */
    while(id != vehicle_goal)
    {
	crossing[ordinal] = id;		/* Storing the crossing ID that we've just visited */
	id = cross[id].nextstep;	/* Jump into the next crossing */
	ordinal++;
    }

    crossing[ordinal] = vehicle_goal;	/* Storing the last crossing, which has not been stored in previous loop */

    /* Initialize the state of the moving object */
    vehicle_edgeFrom = vehicle_initial;
    vehicle_edgeTo = vehicle_edgeFrom;
    vehicle_stepOnEdge = 0;
    int next = 0; /* Moving to the next crossing */

double k = (REAL_SIZE_X-3.5)/100; //zooming rate of initial position
double rate_x = (cross[vehicle_initial].pos.x - ORIGIN_X)/100.0;
double rate_y = (cross[vehicle_initial].pos.y - ORIGIN_Y)/100.0;

double rate_angle = angle_rotation(vehicle_initial, cross[vehicle_initial].nextstep)/100.0;
double angle_trans = 0.0;
//kesini
if(auto_nav==1){
do
{
    /* End when Esc is pressed or the window is closed */
    if (!glfwGetWindowParam(GLFW_OPENED) || glfwGetKey(GLFW_KEY_ESC))
	break;

    /* Window Initialization */
    map_init();

    /* Animating the camera: rotating */		
    angle_trans = angle_trans + rate_angle;
    z_rotation(angle_trans, ORIGIN_X, ORIGIN_Y);
    currentangle = angle_trans;

    /* Showing the map */
    map_show(crossing_number, draw_the_name);

    /* Animating the camera: zooming */
    REAL_SIZE_X = REAL_SIZE_X - k;
    REAL_SIZE_Y = REAL_SIZE_Y - k;
    ORIGIN_X = ORIGIN_X + rate_x;
    ORIGIN_Y = ORIGIN_Y + rate_y;   

    /* Search box initialization */
    search_box_init();

    glColor3f(0.0, 0.0, 0.0);
    search_box_text(30,310,0.7,cross[vehicle_initial].name);
    search_box_text(30,110,0.7,cross[vehicle_goal].name);

    glfwSwapBuffers(); /* Swap the front buffer with the back buffer */
    usleep(30 * 1000); /* Wait for about 30 millisecond */ 
}while(REAL_SIZE_X>3.5);}

/* AUTO NAVIGATION (auto_nav) IS ACTIVE NOW */
do 
{
 do
    {
	/* constant zooming */
	REAL_SIZE_X = 3.5;
	REAL_SIZE_Y = 3.5;

        /* End when Esc is pressed or the window is closed */
        if (glfwGetKey(GLFW_KEY_ESC) || !glfwGetWindowParam(GLFW_OPENED)) 
            break;
 
	/* Setting the moving car as the origin */
	ORIGIN_X = vehicle_x;
	ORIGIN_Y = vehicle_y;
	 
	/* Window Initialization */
  	map_init();

	//Deal with rotation
	currentangle = angle_rotation(vehicle_edgeFrom, cross[vehicle_edgeFrom].nextstep); 
	cross_rotate(vehicle_x, vehicle_y);

	/* Display the map */
        map_show(crossing_number, 1);
	start_goal(vehicle_initial, vehicle_goal);

	//If it meets new crossing, and has to rotate
	if(rotationflag == 1)
	    {
	      z_angle += z_angle_increment;
	    }
	//If it moves forward
	else
	    {
	      z_angle = 0;
	    }  

        /* Move the moving object forward and calculate the coordinate */
        if (vehicle_edgeFrom != vehicle_goal)
        {	
            vehicle_edgeTo = crossing[next + 1];

	    /* Set (x0, y0), (x1, y1) for the current and next crossings */
            double x0 = cross[vehicle_edgeFrom].pos.x; 	/* The last crossing passed, x */
            double y0 = cross[vehicle_edgeFrom].pos.y; 	/* The last crossing passed, y */
            double x1 = cross[vehicle_edgeTo].pos.x; 	/* The next crossing to pass, x */
            double y1 = cross[vehicle_edgeTo].pos.y; 	/* The next crossing to pass, y */

            double distance = hypot(x1 - x0, y1 - y0); 	/* Direct distance */
            int steps = (int)(distance / 0.1);

            /* Move forward on the road and update the coordinate */
	    if(rotationflag == 0)
		{
		  vehicle_stepOnEdge ++;
		}
	      else
		{
		  vehicle_stepOnEdge = 0;
		}
		
            vehicle_x = x0 + (x1 - x0) / steps * vehicle_stepOnEdge; 
            vehicle_y = y0 + (y1 - y0) / steps * vehicle_stepOnEdge;
	    
            if (vehicle_stepOnEdge >= steps) /* After reaching the crossing, enter the next road */
	    { 	
		prev_angle = currentangle;
		z_angle_increment = angle_increment(vehicle_edgeFrom)/10.0;
		rotationflag = 1;
                vehicle_edgeFrom = vehicle_edgeTo; 	/* Increment the index that represents the current crossing on the path */
                vehicle_stepOnEdge = 0; 		/* Reset the index that represents that it is the n-th step on the edge */
		next++;					/* Changing the counter for the next crossing */
            }

        }
	
	//If it meets a new crossing and has to rotate
	if(rotationflag==1)
	    {
	      if(fabs(z_angle) >= fabs(10.0*z_angle_increment))
		{
		  z_rotation(-currentangle, vehicle_x, vehicle_y);
		}
	      else
		{
		  z_rotation(-(prev_angle+z_angle), vehicle_x, vehicle_y);
		}
	    }
	//If it moves forward
	else
	    {
	      z_rotation(-currentangle, vehicle_x, vehicle_y);
	    }

	/* Display the moving object */
	glColor3d(1.0, 1.0, 1.0);
        arrow(vehicle_x, vehicle_y, Radius_Marker);

	/* Search box initialization */
        search_box_init();
	
	glColor3d(0.0,0.0,0.0);
	search_box_text(30,310,0.7,cross[vehicle_initial].name);
	if(vehicle_x != cross[vehicle_goal].pos.x)
	{search_box_text(30,210,0.7,cross[vehicle_edgeTo].name);}
	search_box_text(30,110,0.7,cross[vehicle_goal].name);
	
	/* Telling the user if they have reached destination */
	if(vehicle_x == cross[vehicle_goal].pos.x)
	{
	    search_box_text(30,210,0.7,"-");
  	    glColor3d(1.0,1.0,1.0);
	    search_box_text(30,60,0.8,"You have reached the destination!");
	    glColor3d(1.0,1.0,1.0);
	    rectangle(200,50,300,50,300,20,200,20);
	    glColor3d(0.15,0.15,0.15);
	    search_box_text(213,30,0.8,"Restart");
	    glfwGetMousePos(&mouse_x, &mouse_y);
	    mouse_coordinates(mouse_x-366, mouse_y, &real_x, &real_y);

	    if(mouse_y>663 && mouse_y<695 && mouse_x>200 && mouse_x<300)
	    {
		glColor3d(0.0, 1.0, 0.0);
		rectangle(200,50,300,50,300,20,200,20);
		glColor3d(0.15,0.15,0.15);
		search_box_text(213,30,0.8, "Restart");	
		int click_true = mouse_click_left();
		if(click_true == 1)
		{
			goto begin;
		}
	    }
	}

        glfwSwapBuffers(); /* Swap the front buffer with the back buffer */
        usleep(50 * 1000); /* Wait for about 50 millisecond */ 

    }while(auto_nav == 1);

}while(!glfwGetKey(GLFW_KEY_ESC));

    glfwTerminate();

/* Reporting the trip */
printf("You have traveled these crossings:\n");
for(int j=0;j<ordinal+1;j++)
{
    printf("%d. Crossing name: %s; Crossing ID: %d;\n", j+1, cross[crossing[j]].name, crossing[j]);
}

end:
printf("\nThank you for using ALF MAP 4.0!\n\n");

return 0;
}
