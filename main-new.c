/* "ALF MAP 4.0" */
/* compile: using makefile */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h> 
// #include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <FTGL/ftgl.h>

#define CrossingNumber 100	//The number of crossings = 100
#define MaxName 50		//The maximum number of characters = 50(half-width)
#define Radius_Marker 0.08	//The radius of a moving object
#define Radius_Marker2 0.03 	//The radius of initial position and goal
#define PI 3.14159265
#define SIDEBAR_WIDTH 366
#define SIDEBAR_HEIGHT 768
#define DEFAULT_MAP_SIZE 20.0
#define DEFAULT_NAVIGATION_SIZE 3.5
#define CAMERA_TRANSITION_FRAMES 100

/* Setting up the the real dimension */
double ORIGIN_X = 0.0;
double ORIGIN_Y = 0.0;
double REAL_SIZE_X = DEFAULT_MAP_SIZE;
double REAL_SIZE_Y = DEFAULT_MAP_SIZE;
static double navigation_size = DEFAULT_NAVIGATION_SIZE;
double rot_cons = 0.0;

/* Window size */
int width = 1366, height = SIDEBAR_HEIGHT;

double z_angle = 0.0;		//the angle with respect to z-axis
double currentangle = 0.0;	//define the current angle as we will move to the next crossing
double z_angle_increment = 0.0; //angle increment when you rotate to move to the next crossing
double prev_angle = 0.0;	//define the current angle as we have moved from the previous crossing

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
//0. Crossing ID
//1. Crossing name
//2. Nearest crossing

/* Definition of data structure  */
typedef struct
{
	double x,y;	/* Position on the map (cartesian coordinate) */
} position;		/* A structure that represents positions  */

typedef struct
{
    double left, bottom, right, top;
} sidebar_button;

static const sidebar_button search_menu = {200, 560, 350, 590};
static const sidebar_button search_options[] = {
    {200, 525, 350, 555},
    {200, 490, 350, 520},
    {200, 455, 350, 485}
};
static const char *const search_labels[] = {"crossing ID", "crossing name", "nearest from you"};
static const sidebar_button start_field = {20, 300, 346, 330};
static const sidebar_button goal_field = {20, 100, 346, 130};
static const sidebar_button restart_button = {200, 20, 300, 50};

static position click_position;
static int click_pending;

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
} crossing;

int searchbox_state = 1;
static int entering_crossing_id;
static char crossing_id_input[3];
static int crossing_id_length;

#define CROSSING_NAME_ROWS 8
static const sidebar_button crossing_name_field = {20, 470, 346, 506};
static const sidebar_button previous_name_page = {20, 115, 118, 145};
static const sidebar_button next_name_page = {248, 115, 346, 145};

static struct {
    char query[MaxName];
    int length;
    int matches[CrossingNumber];
    int count;
    int selected;
} name_search;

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
#define FONT_FILENAME "fonts-japanese-gothic.ttf" 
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
	int i,k;		//counters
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
    while (from != goal)
    {
      	    to = cross[from].nextstep;
      	    glVertex2d(cross[from].pos.x, cross[from].pos.y);
      	    glVertex2d(cross[to].pos.x, cross[to].pos.y);
      	    from = to;
    }
  	glEnd();
}

static int searching_crossing_name(void)
{
    return method == 1 && searchbox_state == 1 && !auto_nav && !(click_start && click_goal);
}

static void update_name_matches(void)
{
    name_search.count = 0;
    name_search.selected = 0;
    if (!name_search.length)
        return;

    for (int i = 0; i < crossing_number; ++i)
    {
        if ((click_start && i == vehicle_initial) || (click_goal && i == vehicle_goal))
            continue;
        if (strcasestr(cross[i].name, name_search.query))
            name_search.matches[name_search.count++] = i;
    }
}

static void reset_name_search(void)
{
    name_search.query[0] = '\0';
    name_search.length = 0;
    name_search.count = 0;
    name_search.selected = 0;
}

/* Nearest crossing from user's location method */
static int search_nearest_crossing(int count)
{
    double x, y;
    printf("x = ");
    if (scanf("%lf", &x) != 1 || !isfinite(x))
        return -1;
    printf("y = ");
    if (scanf("%lf", &y) != 1 || !isfinite(y))
        return -1;

    int nearest = 0;
    double nearest_distance = INFINITY;
    for (int i = 0; i < count; ++i)
    {
        double distance = hypot(cross[i].pos.x - x, cross[i].pos.y - y);
        if (distance < nearest_distance)
        {
            nearest_distance = distance;
            nearest = i;
        }
    }
    printf("The nearest crossing is\nName of crossing: %s,ID: %d, Distance: %lf\n",
           cross[nearest].name, cross[nearest].id, nearest_distance);
    return nearest;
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

static int over_map(position cursor)
{
    return cursor.x >= SIDEBAR_WIDTH && cursor.x < width &&
           cursor.y >= 0 && cursor.y < height;
}

static position map_position(position cursor)
{
    /* Undo the viewport and camera rotation to recover a point on the map. */
    double x = 2.0 * (cursor.x - SIDEBAR_WIDTH) / (width - SIDEBAR_WIDTH) - 1.0;
    double y = 1.0 - 2.0 * cursor.y / height;
    double angle = rot_cons * PI / 180.0;
    return (position){
        ORIGIN_X + (x * cos(angle) + y * sin(angle)) * REAL_SIZE_X / 2.0,
        ORIGIN_Y + (y * cos(angle) - x * sin(angle)) * REAL_SIZE_Y / 2.0
    };
}

static void scroll_callback(GLFWwindow* window, double x_offset, double y_offset)
{
    (void)x_offset;
    position cursor;
    glfwGetCursorPos(window, &cursor.x, &cursor.y);
    glfwGetWindowSize(window, &width, &height);
    if (!over_map(cursor))
        return;

    double old_size = auto_nav ? navigation_size : REAL_SIZE_X;
    double new_size = fmin(60.0, fmax(1.0, old_size * exp(-0.12 * y_offset)));
    if (auto_nav)
    {
        navigation_size = new_size;
        return;
    }

    position before = map_position(cursor);
    REAL_SIZE_X = REAL_SIZE_Y = new_size;
    position after = map_position(cursor);
    ORIGIN_X += before.x - after.x;
    ORIGIN_Y += before.y - after.y;
}

static int crossing_at(position cursor, int count)
{
    if (!over_map(cursor))
        return -1;

    position point = map_position(cursor);
    double nearest_distance = REAL_SIZE_X / 200.0;
    int nearest = -1;
    for (int i = 0; i < count; ++i)
    {
        double gap = hypot(point.x - cross[i].pos.x, point.y - cross[i].pos.y);
        if (gap < nearest_distance)
        {
            nearest_distance = gap;
            nearest = i;
        }
    }
    return nearest;
}

static void select_crossing(int selected)
{
    if (!click_start)
    {
        vehicle_initial = selected;
        click_start = 1;
    }
    else
    {
        vehicle_goal = selected;
        click_goal = 1;
    }
    if (click_start && click_goal)
        Dijkstra(vehicle_initial, vehicle_goal, crossing_number);

    entering_crossing_id = 0;
    crossing_id_length = 0;
    crossing_id_input[0] = '\0';
    reset_name_search();
}

static void click_crossing(position cursor, int count)
{
    int hovered = crossing_at(cursor, count);
    if (hovered >= 0)
    {
        glColor3d(0.0, 1.0, 0.0);
        circle(cross[hovered].pos.x, cross[hovered].pos.y, REAL_SIZE_X / 100.0);
    }

    if (!click_pending || click_goal)
        return;
    int selected = crossing_at(click_position, count);
    if (selected < 0 || (click_start && selected == vehicle_initial))
        return;
    select_crossing(selected);
}

static void search_nearest_route(int count)
{
    puts("Input your initial location!(START)");
    int start = search_nearest_crossing(count);
    puts("Input your destination location!(GOAL)");
    int goal = search_nearest_crossing(count);

    if (start >= 0)
    {
        vehicle_initial = start;
        click_start = 1;
    }
    if (goal >= 0 && goal != vehicle_initial)
    {
        vehicle_goal = goal;
        click_goal = 1;
    }
    if (click_start && click_goal)
        Dijkstra(vehicle_initial, vehicle_goal, count);
    searchbox_state = 1;
}

/* Map initialization */
void map_init(GLFWwindow* window)
{
  	glfwGetWindowSize(window, &width, &height); 	/* Get the size of the current window */
        int map_width = width > SIDEBAR_WIDTH ? width - SIDEBAR_WIDTH : 0;
        glViewport(SIDEBAR_WIDTH, 0, map_width, height);
	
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

static double sidebar_height(void)
{
    return fmax(SIDEBAR_HEIGHT, height);
}

static int over_sidebar_button(sidebar_button button, position cursor)
{
    if (height <= 0)
        return 0;
    /* GLFW measures cursor Y from the top, and the sidebar draws from the bottom. */
    double y = (1.0 - cursor.y / height) * sidebar_height();
    return cursor.x >= button.left && cursor.x <= button.right &&
           y >= button.bottom && y <= button.top;
}

static int sidebar_clicked(sidebar_button button)
{
    return click_pending && over_sidebar_button(button, click_position);
}

static void draw_sidebar_button(sidebar_button button, int hovered, int beige_background)
{
    if (hovered)
        glColor3d(0.0, 1.0, 0.0);
    else if (beige_background)
        glColor3d(0.96, 0.8, 0.69);
    else
        glColor3d(1.0, 1.0, 1.0);
    rectangle(button.left, button.top, button.right, button.top,
              button.right, button.bottom, button.left, button.bottom);
}

static int first_name_on_page(void)
{
    return name_search.selected / CROSSING_NAME_ROWS * CROSSING_NAME_ROWS;
}

static sidebar_button crossing_name_row(int row)
{
    int top = 430 - 35 * row;
    return (sidebar_button){20, top - 30, 346, top};
}

static void crossing_name_text(int x, int y, double scale, const char *text)
{
    float advance = ftglGetFontAdvance(font, text);
    if (advance * scale > 306.0)
        scale = 306.0 / advance;
    search_box_text(x, y, scale, text);
}

static void draw_crossing_name_search(position cursor)
{
    glColor3d(1.0, 1.0, 1.0);
    search_box_text(20, 520, 0.85, click_start ? "Find your destination" : "Find your starting crossing");
    draw_sidebar_button(crossing_name_field, 0, 0);
    glColor3d(0.15, 0.15, 0.15);
    crossing_name_text(30, 481, 0.75, name_search.length ? name_search.query : "Type a crossing name");

    if (click_start)
    {
        char start[MaxName + 8];
        snprintf(start, sizeof start, "Start: %s", cross[vehicle_initial].name);
        glColor3d(1.0, 1.0, 1.0);
        crossing_name_text(20, 75, 0.7, start);
    }

    glColor3d(1.0, 1.0, 1.0);
    if (!name_search.length)
        return;
    if (!name_search.count)
    {
        search_box_text(20, 447, 0.7, "No matching crossings");
        return;
    }

    int first = first_name_on_page();
    int end = first + CROSSING_NAME_ROWS;
    if (end > name_search.count)
        end = name_search.count;

    char status[48];
    if (name_search.count == 1)
        search_box_text(20, 447, 0.7, "1 match");
    else
    {
        snprintf(status, sizeof status, "%d-%d of %d matches", first + 1, end, name_search.count);
        search_box_text(20, 447, 0.7, status);
    }

    for (int i = first; i < end; ++i)
    {
        sidebar_button row = crossing_name_row(i - first);
        draw_sidebar_button(row, over_sidebar_button(row, cursor), i == name_search.selected);
        crossing *match = &cross[name_search.matches[i]];
        char label[MaxName + 20];
        snprintf(label, sizeof label, "%s (#%d)", match->name, match->id);
        glColor3d(0.15, 0.15, 0.15);
        crossing_name_text(30, (int)row.bottom + 10, 0.7, label);
    }

    if (first > 0)
    {
        draw_sidebar_button(previous_name_page, over_sidebar_button(previous_name_page, cursor), 0);
        glColor3d(0.15, 0.15, 0.15);
        search_box_text(34, 125, 0.65, "Previous");
    }
    if (end < name_search.count)
    {
        draw_sidebar_button(next_name_page, over_sidebar_button(next_name_page, cursor), 0);
        glColor3d(0.15, 0.15, 0.15);
        search_box_text(276, 125, 0.65, "Next");
    }
}

/* Search box interface */
static void search_box_init(GLFWwindow* window, position cursor)
{

  	glfwGetWindowSize(window, &width, &height); 	/* Get the size of the current window */
        glViewport(0, 0, width, height); 	/* Set the whole window as a viewport */

	glScissor(0, 0, SIDEBAR_WIDTH, height);
		
	glEnable(GL_SCISSOR_TEST);
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    	glClear(GL_COLOR_BUFFER_BIT); 		/* Fill the back buffer with black */
 
  	glMatrixMode(GL_PROJECTION);
    	glLoadIdentity();			 /* Do not convert coordinates except for projection purposes */

    	/* Project the space with this range to a viewport */
	glOrtho(0, width, 0, sidebar_height(), -1.0, 1.0);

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
	line(0, 630, SIDEBAR_WIDTH, 630);
	
	/* Drawing the features */
	search_box_text(10,570, 0.8, "Search a crossing by");
	draw_sidebar_button(search_menu,
        !auto_nav && searchbox_state == 1 && (method == -1 || searching_crossing_name()) &&
        over_sidebar_button(search_menu, cursor), 0);

	/* SEARCHBOX STATE */
	if(searchbox_state == 1)
	{
		glColor3d(0.15,0.15,0.15);
		if(method == -1) search_box_text(240,570,0.6, "click here");
		else if(method == 0) search_box_text(240,570,0.6, "crossing ID");
		else if(method == 1) search_box_text(230,570,0.6, "crossing name");
		else if(method == 2) {search_box_text(220,570,0.6, "nearest from you"); if (click_goal == 0){goto searchbox_state3;}}

        if (searching_crossing_name())
        {
            draw_crossing_name_search(cursor);
            return;
        }
		
		if(method == 0 || method == 1 || method == 2 || auto_nav == 1)
		{
			glColor3d(1.0,1.0,1.0);
			search_box_text(20, 350, 1.0, "Initial crossing :");
			search_box_text(20, 250, 1.0, "The next crossing :");
			search_box_text(20, 150, 1.0, "Final destination :");
            draw_sidebar_button(start_field,
                !auto_nav && method == 0 && !click_start && over_sidebar_button(start_field, cursor), 1);
            glColor3d(0.96, 0.8, 0.69);
            rectangle(20,230,346,230,346,200,20,200);
            draw_sidebar_button(goal_field,
                !auto_nav && method == 0 && click_start && !click_goal && over_sidebar_button(goal_field, cursor), 1);
			glColor3d(0.15,0.15,0.15);
            if (!auto_nav)
            {
                if (!click_start)
                    search_box_text(30, 310, 0.6, entering_crossing_id == 1 ? crossing_id_input : "click here");
                search_box_text(30, 210, 0.7, "-");
                if (!click_goal)
                    search_box_text(30, 110, 0.6, entering_crossing_id == 2 ? crossing_id_input : "click here");
            }
        }
    }

	if(searchbox_state == 2)
	{
        for (int i = 0; i < (int)(sizeof search_options / sizeof search_options[0]); ++i)
        {
            sidebar_button option = search_options[i];
            draw_sidebar_button(option, over_sidebar_button(option, cursor), 1);
            glColor3d(0.15, 0.15, 0.15);
            search_box_text(240 - 10 * i, (int)option.bottom + 10, 0.6, search_labels[i]);
        }
	}

	
	if(searchbox_state == 3)
	{
		searchbox_state3:
		glColor3d(1.0,1.0,1.0);
		search_box_text(10,500,1.0, "Please input on your console!");
		search_box_text(10,470,1.0, "Please press 'E'");
		if(glfwGetKey(window, GLFW_KEY_E)) searchbox_state = 3;
	}
}

static void handle_sidebar_click(void)
{
    if (!click_pending)
        return;

    if (searchbox_state == 1)
    {
        if ((method == -1 || searching_crossing_name()) && sidebar_clicked(search_menu))
            searchbox_state = 2;
        else if (searching_crossing_name())
        {
            int first = first_name_on_page();
            for (int row = 0; row < CROSSING_NAME_ROWS && first + row < name_search.count; ++row)
            {
                if (sidebar_clicked(crossing_name_row(row)))
                {
                    select_crossing(name_search.matches[first + row]);
                    return;
                }
            }
            if (first > 0 && sidebar_clicked(previous_name_page))
                name_search.selected = first - CROSSING_NAME_ROWS;
            else if (first + CROSSING_NAME_ROWS < name_search.count && sidebar_clicked(next_name_page))
                name_search.selected = first + CROSSING_NAME_ROWS;
        }
        else if (method == 0 && !click_start && sidebar_clicked(start_field))
            entering_crossing_id = 1;
        else if (method == 0 && click_start && !click_goal && sidebar_clicked(goal_field))
            entering_crossing_id = 2;
    }
    else if (searchbox_state == 2)
    {
        for (int i = 0; i < (int)(sizeof search_options / sizeof search_options[0]); ++i)
        {
            if (sidebar_clicked(search_options[i]))
            {
                searchbox_state = 1;
                method = i;
                reset_name_search();
                break;
            }
        }
    }
}

static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{
    (void)mods;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_RELEASE)
        return;

    glfwGetCursorPos(window, &click_position.x, &click_position.y);
    click_pending = 1;
    if (!auto_nav && click_position.x < SIDEBAR_WIDTH)
    {
        glfwGetWindowSize(window, &width, &height);
        handle_sidebar_click();
        click_pending = 0;
    }
}

static void crossing_name_char_callback(GLFWwindow* window, unsigned int codepoint)
{
    (void)window;
    if (!searching_crossing_name())
        return;

    /* GLFW delivers Unicode code points, and FTGL and map names use UTF-8. */
    unsigned char utf8[4];
    int bytes;
    if (codepoint < 0x80)
    {
        utf8[0] = codepoint;
        bytes = 1;
    }
    else if (codepoint < 0x800)
    {
        utf8[0] = 0xC0 | (codepoint >> 6);
        utf8[1] = 0x80 | (codepoint & 0x3F);
        bytes = 2;
    }
    else if (codepoint < 0x10000)
    {
        utf8[0] = 0xE0 | (codepoint >> 12);
        utf8[1] = 0x80 | ((codepoint >> 6) & 0x3F);
        utf8[2] = 0x80 | (codepoint & 0x3F);
        bytes = 3;
    }
    else
    {
        utf8[0] = 0xF0 | (codepoint >> 18);
        utf8[1] = 0x80 | ((codepoint >> 12) & 0x3F);
        utf8[2] = 0x80 | ((codepoint >> 6) & 0x3F);
        utf8[3] = 0x80 | (codepoint & 0x3F);
        bytes = 4;
    }

    if (name_search.length + bytes >= (int)sizeof name_search.query)
        return;
    memcpy(name_search.query + name_search.length, utf8, bytes);
    name_search.length += bytes;
    name_search.query[name_search.length] = '\0';
    update_name_matches();
}

static void crossing_name_key(int key, int action)
{
    if (key == GLFW_KEY_BACKSPACE && name_search.length > 0)
    {
        /* Remove the whole last UTF-8 character. */
        do {
            --name_search.length;
        } while (((unsigned char)name_search.query[name_search.length] & 0xC0) == 0x80);
        name_search.query[name_search.length] = '\0';
        update_name_matches();
    }
    else if (key == GLFW_KEY_UP && name_search.selected > 0)
        --name_search.selected;
    else if (key == GLFW_KEY_DOWN && name_search.selected + 1 < name_search.count)
        ++name_search.selected;
    else if (action == GLFW_PRESS && (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) && name_search.count > 0)
        select_crossing(name_search.matches[name_search.selected]);
}

static void search_key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    (void)window;
    (void)scancode;
    (void)mods;
    if (searching_crossing_name() && (action == GLFW_PRESS || action == GLFW_REPEAT))
    {
        crossing_name_key(key, action);
        return;
    }
    if (action != GLFW_PRESS || auto_nav || !entering_crossing_id)
        return;

    int digit = -1;
    if (key >= GLFW_KEY_0 && key <= GLFW_KEY_9)
        digit = key - GLFW_KEY_0;
    else if (key >= GLFW_KEY_KP_0 && key <= GLFW_KEY_KP_9)
        digit = key - GLFW_KEY_KP_0;

    if (digit >= 0 && crossing_id_length < 2)
    {
        crossing_id_input[crossing_id_length++] = '0' + digit;
        crossing_id_input[crossing_id_length] = '\0';
    }
    else if (key == GLFW_KEY_BACKSPACE && crossing_id_length > 0)
    {
        crossing_id_input[--crossing_id_length] = '\0';
    }
    else if ((key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) && crossing_id_length > 0)
    {
        int id = atoi(crossing_id_input);
        crossing_id_length = 0;
        crossing_id_input[0] = '\0';
        if (id >= crossing_number || (entering_crossing_id == 2 && id == vehicle_initial))
            return;

        select_crossing(id);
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
    if (scanf(" %c", &OpenTheMap) != 1) goto end;
    if(OpenTheMap == 'n') goto end;
    while(OpenTheMap!='y'&&OpenTheMap!='n'){printf("Wrong input. Try again!");goto OpenTheMap_question;}

    /* Read the map file */
    crossing_number = map_read("map.dat");
    if (crossing_number <= 0) 
    {
        fprintf(stderr, "couldn't read map file\n");
        exit (1); 
    }

    /* Initialize the graphic environment and open a window */
    if (!glfwInit())
    {
        fprintf(stderr, "could not initialize GLFW\n");
        return 1;
    }
#ifdef __APPLE__
    glfwWindowHint(GLFW_COCOA_RETINA_FRAMEBUFFER, GLFW_FALSE);
#endif
    GLFWwindow* window = glfwCreateWindow(width, height, "Alfi MAP 4.0", NULL, NULL);
    if (window == NULL)
    {
        fprintf(stderr, "could not create the map window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSetMouseButtonCallback(window, mouse_button_callback);
    glfwSetScrollCallback(window, scroll_callback);
    glfwSetKeyCallback(window, search_key_callback);
    glfwSetCharCallback(window, crossing_name_char_callback);

    /* Read and configure the font used for drawing strings */
    font = ftglCreateExtrudeFont(FONT_FILENAME); 
    if (font == NULL) 
    {
        perror(FONT_FILENAME);
        fprintf(stderr, "could not load font\n");
        glfwTerminate();
        return 1;
    }

    ftglSetFontFaceSize(font, 24, 24);
    ftglSetFontDepth(font, 0.01); 
    ftglSetFontOutset(font, 0, 0.1);
    ftglSetFontCharMap(font, ft_encoding_unicode);

begin:
    ORIGIN_X = 0.0;
    ORIGIN_Y = 0.0;
    REAL_SIZE_X = REAL_SIZE_Y = DEFAULT_MAP_SIZE;
    navigation_size = DEFAULT_NAVIGATION_SIZE;
    click_pending = 0;
    rot_cons = 0.0;
    z_angle = 0.0;
    currentangle = 0.0;
    z_angle_increment = 0.0;
    prev_angle = 0.0;
    vehicle_x = 0.0;
    vehicle_y = 0.0;
    vehicle_edgeFrom = -1;
    auto_nav = 0;
    rotationflag = 1;
    click_start = 0;
    click_goal = 0;
    vehicle_initial = -1;
    vehicle_goal = -1;
    method = -1;
    searchbox_state = 1;
    entering_crossing_id = 0;
    crossing_id_length = 0;
    crossing_id_input[0] = '\0';
    reset_name_search();

/* STARTING THE MAIN FUNCTION */

    int vehicle_stepOnEdge=0;	/* The position of the moving object on the road 
                               	(it represents that this is the n-th step) */

    int crossing[100];	/* It stores the ID of crossings that will be traveled  */

    position cursor;


    int draw_the_name = 1;      //1: if you want to draw the crossing name, 0: if you dont want

/* MAP MODE */
do 
    {		
	/* End when Esc is pressed or the window is closed */
        if (glfwWindowShouldClose(window) || glfwGetKey(window, GLFW_KEY_ESCAPE))
	    break; 
  	
	/* Map Window Initialization */
	map_init(window);
	
	/* Display the map */
        map_show(crossing_number, draw_the_name);

	/* Get mouse position */
	glfwGetCursorPos(window, &cursor.x, &cursor.y);
	click_crossing(cursor, crossing_number);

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
     
	/* If the user wants to enter automatic navigation */          
	if (click_start && click_goal && vehicle_initial != vehicle_goal &&
	    glfwGetKey(window, GLFW_KEY_SPACE))
	    {
	      auto_nav = 1;
	    }
      
        if (!searching_crossing_name())
        {
            if (glfwGetKey(window, GLFW_KEY_W))
                ORIGIN_Y += (0.5/20)*REAL_SIZE_X;
            if (glfwGetKey(window, GLFW_KEY_S))
                ORIGIN_Y -= (0.5/20)*REAL_SIZE_Y;
            if (glfwGetKey(window, GLFW_KEY_D))
                ORIGIN_X += (0.5/20)*REAL_SIZE_X;
            if (glfwGetKey(window, GLFW_KEY_A))
                ORIGIN_X -= (0.5/20)*REAL_SIZE_Y;
            if (glfwGetKey(window, GLFW_KEY_R))
                rot_cons += 5.0;
            if (glfwGetKey(window, GLFW_KEY_Q))
                draw_the_name = !draw_the_name;
        }

	  /* Search box initialization */
          search_box_init(window, cursor);

	  //Draw the start and goal
	  if(click_start == 1 && !searching_crossing_name())
	    {
	      glColor3f(0.0, 0.0, 0.0);
	      search_box_text(30,310,0.7,cross[vehicle_initial].name);
	    }
	  if(click_goal == 1 && !searching_crossing_name())
	    {
	      glColor3f(0.0, 0.0, 0.0);
	      search_box_text(30,110,0.7,cross[vehicle_goal].name);
	    }

	  click_pending = 0;

	  if(method == 2 && searchbox_state == 3)
	  {
		search_nearest_route(crossing_number);
	  }
	  glfwSwapBuffers(window); //swap the buffer

	  if (!auto_nav)
	      glfwWaitEventsTimeout(0.03);
    }while(auto_nav == 0);

    if (!auto_nav)
        goto close_map;

    /* Defining the path that will be traveled  */
    Dijkstra(vehicle_initial, vehicle_goal, crossing_number);
  
    vehicle_x = cross[vehicle_initial].pos.x;
    vehicle_y = cross[vehicle_initial].pos.y;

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

    double initial_size = REAL_SIZE_X;
    position initial_origin = {ORIGIN_X, ORIGIN_Y};
    double heading = angle_rotation(vehicle_initial, cross[vehicle_initial].nextstep);
    for (int frame = 0; frame < CAMERA_TRANSITION_FRAMES; ++frame)
    {
        if (glfwWindowShouldClose(window) || glfwGetKey(window, GLFW_KEY_ESCAPE))
            goto close_map;

        double progress = (frame + 1.0) / CAMERA_TRANSITION_FRAMES;
        REAL_SIZE_X = REAL_SIZE_Y = initial_size + progress * (navigation_size - initial_size);
        ORIGIN_X = initial_origin.x + progress * (vehicle_x - initial_origin.x);
        ORIGIN_Y = initial_origin.y + progress * (vehicle_y - initial_origin.y);
        currentangle = progress * heading;

        map_init(window);
        z_rotation(currentangle, ORIGIN_X, ORIGIN_Y);
        map_show(crossing_number, draw_the_name);

        glfwGetCursorPos(window, &cursor.x, &cursor.y);
        search_box_init(window, cursor);
        glColor3d(0.0, 0.0, 0.0);
        search_box_text(30,310,0.7,cross[vehicle_initial].name);
        search_box_text(30,110,0.7,cross[vehicle_goal].name);

        glfwSwapBuffers(window);
        glfwPollEvents();
        usleep(30 * 1000);
    }
    click_pending = 0;

/* AUTO NAVIGATION (auto_nav) IS ACTIVE NOW */
 do
    {
	REAL_SIZE_X = REAL_SIZE_Y = navigation_size;

        /* End when Esc is pressed or the window is closed */
        if (glfwGetKey(window, GLFW_KEY_ESCAPE) || glfwWindowShouldClose(window)) 
            break;
 
	/* Setting the moving car as the origin */
	ORIGIN_X = vehicle_x;
	ORIGIN_Y = vehicle_y;
	 
	/* Window Initialization */
  	map_init(window);

	//Deal with rotation
	if (vehicle_edgeFrom != vehicle_goal)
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
		    int steps = (int)fmax(1.0, distance / 0.1);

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
		z_angle_increment = vehicle_edgeTo == vehicle_goal ? 0.0 : angle_increment(vehicle_edgeFrom)/10.0;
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
        glfwGetCursorPos(window, &cursor.x, &cursor.y);
        search_box_init(window, cursor);
	
	glColor3d(0.0,0.0,0.0);
	search_box_text(30,310,0.7,cross[vehicle_initial].name);
	if(vehicle_edgeFrom != vehicle_goal)
	{search_box_text(30,210,0.7,cross[vehicle_edgeTo].name);}
	search_box_text(30,110,0.7,cross[vehicle_goal].name);
	
	/* Telling the user if they have reached destination */
	if(vehicle_edgeFrom == vehicle_goal)
	{
	    search_box_text(30,210,0.7,"-");
  	    glColor3d(1.0,1.0,1.0);
	    search_box_text(30,60,0.8,"You have reached the destination!");
        draw_sidebar_button(restart_button, over_sidebar_button(restart_button, cursor), 0);
        glColor3d(0.15, 0.15, 0.15);
        search_box_text(213, 30, 0.8, "Restart");
        if (sidebar_clicked(restart_button))
            goto begin;
    }
    click_pending = 0;

        glfwSwapBuffers(window); /* Swap the front buffer with the back buffer */
        glfwPollEvents();
        usleep(50 * 1000); /* Wait for about 50 millisecond */ 

    }while(auto_nav == 1);

/* Reporting the trip */
printf("You have traveled these crossings:\n");
for(int j=0;j<ordinal+1;j++)
{
    printf("%d. Crossing name: %s; Crossing ID: %d;\n", j+1, cross[crossing[j]].name, crossing[j]);
}

close_map:
    ftglDestroyFont(font);
    glfwTerminate();

end:
printf("\nThank you for using ALF MAP 4.0!\n\n");

return 0;
}
