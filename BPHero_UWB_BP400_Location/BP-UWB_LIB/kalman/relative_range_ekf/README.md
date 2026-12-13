# `relative_range_ekf`

התיקייה מכילה שלושה מודולים נפרדים שמיועדים גם לקושחה וגם להרצה מתוך
הסימולטור:

- ‏`relative_range_ekf.c/.h` — מסנן EKF לזוג קנוני יחיד.
- ‏`relative_pair_guidance.c/.h` — ליבת guidance חסרת מצב.
- ‏`relative_pair_guidance_runtime.c/.h` — ניהול אופציונלי של active/readiness
  עבור ה־peers של node מקומי.

כל הזיכרון מוקצה על ידי הקורא. אין שימוש ב־`malloc`, במצב גלובלי או בתלות
במערכת הפעלה.

## EKF

`RelativeRangeEKF_t` עוקב אחר המצב היחסי:

```text
[r_x, r_y, v_x, v_y]
```

הקלטים הם תאוצה יחסית ב־XY ומדידת טווח סקלרית. ה־API הציבורי כולל:

- `RelativeRangeEKF_ConfigDefault`
- `RelativeRangeEKF_Init`
- `RelativeRangeEKF_PredictTo`
- `RelativeRangeEKF_Predict`
- `RelativeRangeEKF_Update`
- `RelativeRangeEKF_Step`
- `RelativeRangeEKF_GetEstimate`

ה־estimate מיוצא כ־`RelativeRangeEKFEstimate_t`, בכיוון הקנוני
`p_j - p_i` עבור `(i, j)`.

## Guidance

‏`RelativePairGuidance_Compute` מקבל מערך caller-owned של
‏`RelativePairGuidancePairInput_t`. כל רשומה מכילה:

- האם ה־peer פעיל.
- סימן הכיוון של ה־estimate הקנוני מנקודת מבטו של ה־node המקומי.
- מרחק רצוי.
- ‏`RelativeRangeEKFEstimate_t`.

‏`weight` חייב להיות סופי ובתחום `(0, 1]`; הוא מכפיל גם את תרומת הכיוון וגם
את המהירות הרצויה. קוראים חיצוניים שמקצים את המבנה בעצמם חייבים לאתחל אותו
במפורש — אפס אינו זוג פעיל חוקי.

הפונקציה מחשבת מהירות רצויה מסכום שגיאות המרחק המוחלטות, כיוון רצוי מסכום
הווקטורים החתומים, ולבסוף:

```text
desired_acceleration = (desired_velocity - current_velocity) / control_dt
```

כאשר אין peers פעילים מוחזרת תאוצה שמבקשת לעצור:

```text
-current_velocity / control_dt
```

המודול אינו מאתחל, מעדכן או מחזיק EKF.

## Guidance runtime

‏`RelativePairGuidanceRuntime_t` מחזיק מערך בגודל מספר ה־peers המקומיים
(`node_count - 1`), יחד עם readiness נפרד לתאוצה ולטווח.

- שינוי active מנקה readiness ישן.
- כל peer פעיל חייב לקבל את שני סוגי המידע לפני חישוב.
- חישוב מוצלח צורך את readiness של ה־peers הפעילים.
- חישוב שנכשל אינו צורך readiness.
- ‏local estimates ו־estimates שהתקבלו בתקשורת מוזנים דרך אותו API.

‏`ConfigurePeer` מיועד לאתחול חד־פעמי של `direction_sign` ושל המרחק הרצוי.
לאחר האתחול, `SetDesiredDistance` משנה רק את המרחק ואינו נוגע בכיוון,
ב־estimate או ב־readiness. פעולות `ClearPeerReadiness` ו־
`ClearAllReadiness` הן hooks מפורשים עבור קושחה, recovery ו־diagnostics;
זרימה רגילה אינה צריכה לקרוא להן לאחר כל חישוב, משום שחישוב מוצלח כבר צורך
את ה־readiness הפעיל.

ה־runtime אינו מחזיק `RelativeRangeEKF_t` ואינו מגדיר מדיניות בעלות על
מסננים. דוגמת זרימת קושחה מלאה נמצאת ב־
[`RELATIVE_PAIR_GUIDANCE.md`](RELATIVE_PAIR_GUIDANCE.md).

קובצי ה־runtime נמצאים בספריית `BP-UWB_LIB`, אך פרויקט Keil STM32 שנשמר
במאגר אינו כולל אותם עדיין ברשימת קובצי המקור. לכן עצם הוספת ה־API כאן אינה
מוסיפה flash לקושחה הנוכחית; צרכן קושחה עתידי יצטרך לצרף את המודול במפורש.

## קומפילציה מקומית

```powershell
gcc -std=c99 -Wall -Wextra -Werror -c relative_range_ekf.c -I .
gcc -std=c99 -Wall -Wextra -Werror -c relative_pair_guidance.c -I .
gcc -std=c99 -Wall -Wextra -Werror -c relative_pair_guidance_runtime.c -I .
```

## חיבור לסימולטור

אותם קובצי C נבנים ל־DLL/SO אחד:

```powershell
python scripts/build_relative_range_ekf.py
```

תוצרים:

- Windows: `simulator/native/build/relative_range_ekf.dll`
- Linux: `simulator/native/build/librelative_range_ekf.so`

ה־backends של ה־EKF, ליבת ה־guidance וה־guidance runtime נבחרים בנפרד.
runtime מסוג C מחייב ליבת guidance מסוג C. במצב זה ה־runtime ב־C הוא מקור
האמת ל־active ול־readiness; מפות ה־Python הן מראה לצורכי diagnostics בלבד.
הסימולטור מרענן את המראה במפורש לאחר אתחול, פרסום estimate, שינוי connectivity
וניסיון חישוב. שאילתת המוכנות עצמה אינה משנה את המפות.
אם נבחר backend מסוג C והספרייה חסרה או שה־ABI אינו מתאים, מתקבלת שגיאה
מפורשת ללא fallback שקט.
