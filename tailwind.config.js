/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{js,ts,jsx,tsx}'],
  theme: {
    extend: {
      colors: {
        eng: {
          bg: '#080D14',
          sidebar: '#0D141E',
          panel: '#111C29',
          border: '#243244',
          text: '#F1F5F9',
          muted: '#94A3B8',
          accent: '#38BDF8',
          teal: '#14B8A6',
          warn: '#F59E0B',
          critical: '#EF4444',
        },
      },
      fontFamily: {
        sans: ['Inter', 'system-ui', '-apple-system', 'Segoe UI', 'Roboto', 'sans-serif'],
        mono: ['JetBrains Mono', 'Cascadia Code', 'Consolas', 'monospace'],
      },
    },
  },
  plugins: [],
};
