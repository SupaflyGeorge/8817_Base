# 8817 simulation study

[Run 4](https://github.com/SupaflyGeorge/8817_Base/actions/runs/49835051440) at e11aeae. One observation per setting. These results are screening data for simulation only.

Only hub entries through 20 seconds count toward 50 and 60. Completion includes overtime.

|Group|N|Mean at 20|50+|60+|Complete|Done by 20|Minimum V|
|---|---:|---:|---:|---:|---:|---:|---:|
|battery|20|50.10|12|1|20|15|9.54|
|control|20|51.30|12|0|20|17|9.53|
|defender|20|50.50|10|0|20|17|9.50|
|start|20|50.95|14|0|20|15|9.53|
|vision|20|47.45|5|0|20|9|9.53|

|Group|N|Mean at 20|50+|60+|Complete|Done by 20|Minimum V|
|---|---:|---:|---:|---:|---:|---:|---:|
|depot 0.90|10|52.20|8|0|10|4|9.55|
|depot 0.94|10|54.20|8|1|10|7|9.62|
|depot 1.00|10|53.30|9|0|10|9|9.59|
|depot 1.02|10|53.50|8|0|10|10|9.54|
|depot 1.04|10|52.70|8|0|10|10|9.62|
|trench 0.90|10|44.80|0|0|10|2|9.53|
|trench 0.94|10|46.80|5|0|10|3|9.54|
|trench 1.00|10|48.00|3|0|10|9|9.54|
|trench 1.02|10|47.50|1|0|10|9|9.53|
|trench 1.04|10|47.60|3|0|10|10|9.50|

|Group|N|Mean at 20|50+|60+|Complete|Done by 20|Minimum V|
|---|---:|---:|---:|---:|---:|---:|---:|
|depot Blue|25|55.40|23|1|25|17|9.55|
|depot Red|25|50.96|18|0|25|23|9.54|
|trench Blue|25|45.84|1|0|25|20|9.50|
|trench Red|25|48.04|11|0|25|13|9.53|

## Paired stress results

Each change compares the same route, alliance and pickup factor against control.
On target requires completion by 20 s and at least 50 credited fuel by then.
Recovery counts the routine flag. Contact counts runs with at least one contact.

|Scenario|Route|Side|N|Mean change|Worst at 20|On target|Contact|Recovery|
|---|---|---|---:|---:|---:|---:|---:|---:|
|battery|depot|Blue|5|-1.2|53|4|0|0|
|battery|depot|Red|5|-1.8|48|4|0|0|
|battery|trench|Blue|5|-1.8|39|0|0|1|
|battery|trench|Red|5|+0.0|44|2|0|0|
|control|depot|Blue|5|+0.0|55|4|0|0|
|control|depot|Red|5|+0.0|48|4|0|0|
|control|trench|Blue|5|+0.0|45|0|0|0|
|control|trench|Red|5|+0.0|43|2|0|0|
|defender|depot|Blue|5|+0.6|56|4|4|0|
|defender|depot|Red|5|-1.2|48|3|5|0|
|defender|trench|Blue|5|-2.2|43|0|5|0|
|defender|trench|Red|5|-0.4|47|1|5|0|
|start|depot|Blue|5|-1.2|55|3|0|0|
|start|depot|Red|5|+0.0|50|5|0|0|
|start|trench|Blue|5|+0.0|43|1|0|0|
|start|trench|Red|5|-0.2|46|2|0|0|
|vision|depot|Blue|5|-5.2|46|2|0|0|
|vision|depot|Red|5|-2.2|47|2|0|0|
|vision|trench|Blue|5|-2.8|40|0|0|0|
|vision|trench|Red|5|-5.2|38|0|0|0|

