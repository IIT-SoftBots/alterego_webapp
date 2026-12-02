// Adriano's screen is 480 x 800 portrait (3:5). The page is laid out at exactly that size (css/main.css, "stage")
// and this scales it to fit the window, keeping the proportions: 1 on the robot, smaller or larger elsewhere.
(function () {
    var W = 480, H = 800;
    function fit() {
        var s = Math.min(window.innerWidth / W, window.innerHeight / H);
        document.documentElement.style.setProperty('--stage-scale', String(s > 0 ? s : 1));
    }
    fit();
    window.addEventListener('resize', fit);
})();
